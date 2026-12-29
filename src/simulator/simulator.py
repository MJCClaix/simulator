import json
import multiprocessing as mp
import random
import time
from multiprocessing import shared_memory
from multiprocessing.synchronize import Event as MpEvent
from multiprocessing.synchronize import Lock as MpLock

import cv2
import math
import mujoco
import mujoco.viewer
import numpy as np
import softcam
from numba import njit, prange
from pydantic.dataclasses import dataclass

from simulator.camera_renderer import CameraRenderer, configure_filament
from simulator.paths import (
    robot_specs_file_path,
    robot_urdf_path,
    scene_parameters_file_path,
    textures_folder_path,
)
from simulator.robots.robot_2026.robot2026 import Robot2026
from simulator.robots.softwares_base.software import SoftwareResources
from simulator.scenes.scene_model import SceneModel
from simulator.specs.robot_specs import RobotSpecs
from simulator.specs.scene_parameters import SceneParameters

# Résolution et fréquence de la caméra virtuelle softcam (Full HD)
CAMERA_WIDTH = 1920
CAMERA_HEIGHT = 1080
CAMERA_FPS = 30
# Fréquence et résolution des ombres de la fenêtre 3D, réduites pour laisser le GPU à la caméra
VIEWER_FPS = 30
VIEWER_SHADOW_SIZE = 1024
# Composantes de l'état physique partagées entre le processus principal et le processus caméra
STATE_SIGNATURE = int(mujoco.mjtState.mjSTATE_FULLPHYSICS)
# Écart-type du bruit de la caméra (niveaux 0-255) et nombre de motifs de bruit pré-générés
NOISE_SIGMA = 4.0
NOISE_BANK_SIZE = 16
# Écart-type du flou de la caméra, en pixels
BLUR_SIGMA = 0.5


@dataclass
class SimulatorResources:
    robot_specs: RobotSpecs
    scene_parameters: SceneParameters


def load_resources() -> SimulatorResources:
    with open(robot_specs_file_path) as f:
        robot_specs = RobotSpecs(**json.load(f))

    with open(scene_parameters_file_path) as f:
        scene_parameters = SceneParameters(**json.load(f))

    return SimulatorResources(robot_specs=robot_specs, scene_parameters=scene_parameters)


def configure_collisions(model: mujoco.MjModel):
    """ Déplace les collisions du robot vers le groupe 3"""
    for geom_id in range(model.ngeom):
        body_name = mujoco.mj_id2name(
            model,
            mujoco.mjtObj.mjOBJ_BODY,
            model.geom_bodyid[geom_id]
        )

        if body_name and body_name.startswith("robot/") and model.geom_group[geom_id] == 0:
            model.geom_group[geom_id] = 3


def build_simulator_model(simulator_resources: SimulatorResources) -> tuple[mujoco.MjModel, mujoco.MjData, SoftwareResources]:
    sim_spec = mujoco.MjSpec()

    sim_spec.visual.quality.shadowsize = VIEWER_SHADOW_SIZE
    configure_filament(sim_spec)

    scene = SceneModel(sim_spec, simulator_resources.scene_parameters, textures_folder_path)
    robot = Robot2026(robot_urdf_path, simulator_resources.robot_specs)
    software_resources = robot.get_software()

    scene.add_robot(robot)

    sim_model, sim_data = scene.compile()

    return sim_model, sim_data, software_resources


def build_noise_bank(count: int, height: int, width: int) -> np.ndarray:
    """Pré-génère `count` motifs de bruit gaussien en int16, avec un tirage par bloc 2x2 partagé entre les canaux."""
    blocks_h = (height + 1) // 2
    blocks_w = (width + 1) // 2
    return np.rint(np.random.normal(0.0, NOISE_SIGMA, size=(count, blocks_h, blocks_w))).astype(np.int16)


@njit(parallel=True, cache=True)
def _noisy_bgr_kernel(image_rgba: np.ndarray, noise_bank: np.ndarray, noise_index: int, output: np.ndarray) -> None:
    """Convertit RGBA en BGR et ajoute le bruit pré-généré en parallèle (prange), dans `output` sans tableau temporaire"""
    height, width, channels = output.shape
    noise = noise_bank[noise_index]
    for y in prange(height):
        for x in range(width):
            n = noise[y // 2, x // 2]
            for c in range(channels):
                value = np.int16(image_rgba[y, x, channels - 1 - c]) + n
                output[y, x, c] = min(max(value, 0), 255)


def add_blur(image: np.ndarray) -> np.ndarray:
    return cv2.GaussianBlur(image, (3, 3), sigmaX=BLUR_SIGMA)


def prepare_simulator() -> tuple[mujoco.MjModel, mujoco.MjData, SoftwareResources]:
    """ Charge les ressources, construit le modèle MuJoCo et applique la configuration des collisions"""
    model, data, software_resources = build_simulator_model(load_resources())
    configure_collisions(model)
    return model, data, software_resources


def camera_process_main(state_shm_name: str, state_size: int, lock: MpLock, stop_event: MpEvent) -> None:
    """Rend la caméra du robot à CAMERA_FPS dans un processus dédié et envoie les images à softcam

    Le modèle MuJoCo est reconstruit dans ce processus. L'état physique est lu depuis la mémoire partagée
    sous verrou, puis le rendu se fait hors verrou pour ne pas bloquer la physique.
    Le renderer et la caméra softcam sont créés et utilisés uniquement dans ce processus (contexte graphique lié au processus).
    """
    sim_model, _, _ = prepare_simulator()
    renderer = CameraRenderer(sim_model, "camera", CAMERA_WIDTH, CAMERA_HEIGHT)
    camera = softcam.camera(CAMERA_WIDTH, CAMERA_HEIGHT, CAMERA_FPS)
    period = 1 / CAMERA_FPS
    snapshot = mujoco.MjData(sim_model)
    local_state = np.empty(state_size, dtype=np.float64)

    noise_bank = build_noise_bank(NOISE_BANK_SIZE, CAMERA_HEIGHT, CAMERA_WIDTH)
    noisy_bgr = np.empty((CAMERA_HEIGHT, CAMERA_WIDTH, 3), dtype=np.uint8)

    shared_memory_block = shared_memory.SharedMemory(name=state_shm_name)
    shared_state = np.ndarray((state_size,), dtype=np.float64, buffer=shared_memory_block.buf)

    try:
        while not stop_event.is_set():
            frame_start = time.perf_counter()

            with lock:
                np.copyto(local_state, shared_state)

            # Calcul des poses (corps, géométries et caméras) à partir de l'état physique copié
            mujoco.mj_setState(sim_model, snapshot, local_state, STATE_SIGNATURE)
            mujoco.mj_kinematics(sim_model, snapshot)
            mujoco.mj_camlight(sim_model, snapshot)

            image = renderer.render(snapshot)

            # softcam attend une image BGR de la taille exacte de la caméra
            # noinspection PyTypeChecker
            _noisy_bgr_kernel(image, noise_bank, random.randint(0, NOISE_BANK_SIZE - 1), noisy_bgr)
            blurred_image = add_blur(noisy_bgr)
            camera.send_frame(blurred_image)

            # Attente jusqu'à la prochaine image, interrompue immédiatement si on demande l'arrêt
            remaining = period - (time.perf_counter() - frame_start)
            if remaining > 0:
                stop_event.wait(remaining)

    finally:
        # La vue numpy doit être libérée avant de fermer la mémoire partagée
        del shared_state
        shared_memory_block.close()
        renderer.close()
        camera.delete()


def main():
    sim_model, sim_data, software_resources = prepare_simulator()

    state_size = mujoco.mj_stateSize(sim_model, STATE_SIGNATURE)
    shared_memory_block = shared_memory.SharedMemory(create=True, size=state_size * np.dtype(np.float64).itemsize)
    shared_state = np.ndarray((state_size,), dtype=np.float64, buffer=shared_memory_block.buf)

    # Contexte spawn : le processus caméra démarre proprement, sans hériter du contexte OpenGL du viewer
    mp_context = mp.get_context("spawn")
    lock = mp_context.Lock()
    stop_event = mp_context.Event()
    camera_process = mp_context.Process(
        target=camera_process_main,
        args=(shared_memory_block.name, state_size, lock, stop_event),
        daemon=True,
    )

    software_resources.software.init()
    software_resources.software.start()

    # État initial publié avant le démarrage du processus caméra
    mujoco.mj_getState(sim_model, sim_data, shared_state, STATE_SIGNATURE)

    viewer_period = 1 / VIEWER_FPS
    last_sync = 0.0

    try:
        with mujoco.viewer.launch_passive(sim_model, sim_data) as viewer:
            camera_process.start()

            while viewer.is_running():

                step_start = time.time()

                with lock:
                    for i in range(len(software_resources.motors_speeds)):
                        # Vitesse du joint de la roue (rad/s), convertie en tours/s moteur comme le codeur du robot
                        joint_id = sim_model.actuator_trnid[i, 0]
                        wheel_speed = sim_data.qvel[sim_model.jnt_dofadr[joint_id]]
                        software_resources.motors_speeds[i] = wheel_speed * software_resources.reduction_ratio / (2 * math.pi)

                    for i, command in enumerate(software_resources.motors_commands):
                        sim_data.ctrl[i] = command / 255  # PWM signé -> fraction du couple max (-1 à 1)

                    # Simulation physique puis publication de l'état pour le processus caméra
                    # noinspection PyArgumentList
                    mujoco.mj_step(sim_model, sim_data)
                    software_resources.sim_clock[0] += sim_model.opt.timestep
                    mujoco.mj_getState(sim_model, sim_data, shared_state, STATE_SIGNATURE)

                # Synchronisation du viewer 3D, limitée à VIEWER_FPS
                if step_start - last_sync >= viewer_period:
                    viewer.sync()
                    last_sync = step_start

                # Gestion du temps de simulation
                dt = sim_model.opt.timestep - (time.time() - step_start)
                if dt > 0:
                    time.sleep(dt)

    finally:
        stop_event.set()
        if camera_process.is_alive():
            camera_process.join(timeout=5)
            if camera_process.is_alive():
                camera_process.terminate()
        del shared_state
        shared_memory_block.close()
        shared_memory_block.unlink()

if __name__ == "__main__":
    main()

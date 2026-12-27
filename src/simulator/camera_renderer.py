import mujoco
import mujoco.studio.window  # enregistre les ressources Filament, requis avant de créer le contexte
import numpy as np
from mujoco import mjrf
from mujoco.rendering.filament.model_scene import ModelScene
from mujoco.rendering.filament.renderer import Renderer, View

# Éclairage par la seule lumière de plafond : la lumière ambiante écrasait le relief du robot
CEILING_LIGHT_INTENSITY = 2_700_000.0
AMBIENT_LIGHT_INTENSITY = 0.0


def configure_filament(sim_spec: mujoco.MjSpec) -> None:
    """Ajoute au modèle les options Filament de la caméra (à appeler avant la compilation)"""
    options = {
        "filament.ao.enabled": 0.0,
        "filament.fallback.scene_light_intensity": CEILING_LIGHT_INTENSITY,
        "filament.fallback.environment_light_intensity": AMBIENT_LIGHT_INTENSITY,
    }
    for name, value in options.items():
        sim_spec.add_numeric(name=name, data=[value], size=1)


class CameraRenderer:
    """Rendu hors écran d'une caméra du modèle avec MJRF (Filament), réglé pour la vitesse

    Les ombres, reflets, ciel, brume, lumière de caméra et post-traitement sont désactivés. L'anticrénelage suit
    `visual.quality.offsamples`. La lecture en RGBA est nettement plus rapide qu'en RGB.
    Le contexte graphique est lié au thread qui crée l'objet.
    """

    def __init__(self, model: mujoco.MjModel, camera_name: str, width: int, height: int) -> None:
        camera_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
        if camera_id == -1:
            raise ValueError(f"The camera '{camera_name}' does not exist.")

        self._model = model
        self._camera = mujoco.MjvCamera()
        self._camera.type = int(mujoco.mjtCamera.mjCAMERA_FIXED)
        self._camera.fixedcamid = camera_id

        # Vulkan est absent des paquets MuJoCo pour Windows : OpenGL est demandé explicitement
        context = mjrf.Context(mjrf.ContextConfig(graphics_api=mjrf.GraphicsApi.GRAPHICS_API_OPENGL))
        self._image = np.zeros((height, width, 4), dtype=np.uint8)
        self._renderer: Renderer | None = Renderer(context)
        self._renderer.target("image", self._image, mjrf.PixelFormat.PIXEL_FORMAT_RGBA8)
        self._model_scene: ModelScene | None = ModelScene(context, model, self._renderer.scene("scene"))
        self._view = View(
            scene="scene",
            target="image",
            post_processing=False,
            reflections=False,
            shadows=False,
            skybox=False,
            haze=False,
            headlight=False,
        )

    def render(self, data: mujoco.MjData) -> np.ndarray:
        """Rend la caméra et renvoie l'image RGBA (tampon interne, réécrit à chaque appel)"""
        if self._renderer is None or self._model_scene is None:
            raise RuntimeError("render cannot be called after close.")

        self._model_scene.update(data)
        self._view.camera = mujoco.mjv_camera2GLCamera(self._model, data, self._camera)
        self._renderer.render([self._view])
        return self._image

    def close(self) -> None:
        """Libère les ressources graphiques : la scène du modèle avant le contexte qui la porte"""
        self._model_scene = None
        self._renderer = None

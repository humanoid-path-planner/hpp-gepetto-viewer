import logging
import os
import time
import warnings
from dataclasses import dataclass, field
from urllib.parse import quote
from uuid import uuid4

# Suppress GTK warnings
os.environ.setdefault("GTK_MODULES", "")
os.environ.setdefault("NO_AT_BRIDGE", "1")

try:
    import hppfcl
except ImportError:
    raise ImportError("hppfcl not found, but it is currently required by this viewer.")

import threading

import numpy as np
import pinocchio as pin
from pinocchio.visualize import BaseVisualizer

try:
    import trimesh  # Required by viser
    import viser

    # Suppress viser verbose logging
    logging.getLogger("viser").setLevel(logging.WARNING)
except ImportError:
    import_viser_succeed = False
else:
    import_viser_succeed = True


MESH_TYPES = (hppfcl.BVHModelBase, hppfcl.HeightFieldOBBRSS, hppfcl.HeightFieldAABB)

# Larger meshes are not clickable by default: the browser tests every triangle
# of clickable meshes on each pointer move.
CLICKABLE_TRIANGLE_LIMIT = 20000

_FRAME_TYPE_GROUPS = {
    pin.FrameType.OP_FRAME: "op_frames",
    pin.FrameType.JOINT: "joints",
    pin.FrameType.FIXED_JOINT: "fixed_joints",
    pin.FrameType.BODY: "bodies",
    pin.FrameType.SENSOR: "sensors",
}

_LANDMARK_COLORS = np.array(
    [
        [[255, 0, 0], [255, 0, 0]],
        [[0, 255, 0], [0, 255, 0]],
        [[0, 0, 255], [0, 0, 255]],
    ],
    dtype=np.uint8,
)

_TRAJECTORY_COLORS = (
    (0, 114, 178),
    (230, 159, 0),
    (0, 158, 115),
    (204, 121, 167),
    (213, 94, 0),
    (86, 180, 233),
    (240, 228, 66),
)


@dataclass
class _TrajectoryState:
    path_name: str
    handle: object
    label: object
    folder: object = None


@dataclass
class _PathPlayerState:
    current: object = None
    paths: dict = field(default_factory=dict)
    counter: int = 0
    playing: bool = False
    thread: object = None
    update_lock: bool = False


@dataclass
class _DisplayState:
    collisions: bool = False
    contact_surfaces: bool = False
    large_mesh_clicks: bool = False
    shadows: bool = False
    visuals: bool = True


@dataclass
class _PlaybackUpdateRateState:
    visuals_fps: float = 30.0
    collisions_fps: float = 30.0
    frames_fps: float = 30.0
    contact_surfaces_fps: float = 30.0
    last_updates: dict = field(default_factory=dict)


@dataclass
class _SelectionState:
    node_name: str | None = None
    geom_name: str | None = None
    geom_type: str | None = None
    frame_id: int | None = None


@dataclass
class _OverlayState:
    target_name: str
    handle: object
    transform_handle: object = None
    node_name: str | None = None
    geometry_type: object = None
    geom_id: int | None = None
    frame_id: int | None = None
    contact_joint_name: str | None = None
    is_static: bool = False
    initialized: bool = False
    last_position: object = None
    last_rotation: object = None


@dataclass
class _FrameGroupState:
    group: str
    frame_ids: list
    handles: list  # one add_frame handle per frame


@dataclass
class _GeometryFrameState:
    geom_id: int
    frames: tuple
    is_static: bool = False
    initialized: bool = False
    last_position: object = None
    last_rotation: object = None


@dataclass
class _BatchedGeometryEntry:
    node_name: str


@dataclass
class _BatchedGeometryState:
    handle: object
    entries: list
    geom_ids: list
    positions: np.ndarray
    wxyzs: np.ndarray
    is_static: bool = False
    initialized: bool = False


@dataclass
class _ProfilerEntry:
    total: float = 0.0
    count: int = 0
    max: float = 0.0
    unit: str = "ms"


@dataclass
class _ProfilerState:
    enabled: bool = False
    print_every: int = 0
    reset_after_print: bool = False
    animation_frames: int = 0
    entries: dict = field(default_factory=dict)


def _landmark_segments(size):
    """Return Gepetto-GUI landmark segments: x=red, y=green, z=blue."""
    length = float(size)
    return np.array(
        [
            [[0.0, 0.0, 0.0], [length, 0.0, 0.0]],
            [[0.0, 0.0, 0.0], [0.0, length, 0.0]],
            [[0.0, 0.0, 0.0], [0.0, 0.0, length]],
        ],
        dtype=np.float32,
    )


class Viewer(BaseVisualizer):
    """A Pinocchio visualizer using Viser with Gepetto-GUI style hierarchy."""

    _shared_server = None

    def __init__(self, robot, problem=None):
        if not import_viser_succeed:
            msg = (
                "Error while importing the viewer client.\n"
                "Check whether viser and its dependencies are properly installed.\n"
                "Required packages: viser, trimesh\n"
                "Install with: pip install --user viser trimesh"
            )
            raise ImportError(msg)

        model = robot.model()
        collision_model = None
        if callable(robot.geomModel):
            collision_model = robot.geomModel()
        visual_model = None
        if callable(robot.visualModel):
            visual_model = robot.visualModel()

        super().__init__(
            model,
            collision_model,
            visual_model,
            copy_models=False,
            data=None,
            collision_data=None,
            visual_data=None,
        )
        self.viser_frames = {}
        self._display = _DisplayState()
        self._playback_update_rates = _PlaybackUpdateRateState()
        self._path_player = _PathPlayerState()
        self._selection = _SelectionState()
        self._node_to_geom_info = {}
        self._large_meshes = []
        self.viewerRootNodeName = None
        self.framesRootNodeName = None
        self.framesRootFrame = None
        self._frame_groups = {}
        self._frame_axes_length = 0.1
        self._frame_axes_radius = 0.003
        self.frame_focus_dropdown = None
        self._frame_focus_targets = {}
        self._frame_focus_labels = {}
        self._focused_frame_checkbox = None
        self._selection_name_text = None
        self._selection_type_text = None
        self._focus_button = None
        self._visual_geometry_frames = []
        self._visual_batched_geometry_frames = []
        self._visual_display_handles = []
        self._collision_geometry_frames = []
        self._profiler = _ProfilerState()
        self._landmarks = {}
        self._scene_frames = {}
        self._scene_frames_root = None
        self._scene_frames_root_name = f"__hpp_scene_frames_{uuid4().hex}"
        self._scene_frame_tree_root = None
        self._scene_frame_tree_children = []
        self._scene_frame_tree_folders = {}
        self._scene_frame_tree_toggles = {}
        self._scene_frame_tree_folder_targets = {}
        self._scene_frame_tree_folder_toggles = {}
        self.scene_frame_filter = None
        self._path_trajectories = {}
        self._viewer_initialized = False
        self.start_qt_viewer = False
        self._react_graph_viewer_port = 6789
        self._react_graph_viewer_host = "localhost"
        self._web_socket_bridge_port = 8765
        self._web_socket_bridge_host = "localhost"

        self.problem = problem
        self.graph = None
        if problem is not None:
            try:
                self.graph = problem.constraintGraph()
            except AttributeError:
                pass
        self._robot = robot
        self._config_queue = None
        self._contact_surface_frames = {}
        self._contact_surface_joints = {}
        self._contact_surfaces_root = None
        self._graph_thread = None
        self._last_config = None
        self._displayed_config = None

    def __call__(self, q):
        """Allow calling viewer as v(q) for compatibility with Gepetto-GUI."""
        if not self._viewer_initialized:
            if hasattr(self, "viewer") and self.viewer is not None:
                self.loadViewerModel()
            else:
                self.initViewer(loadModel=True)
        self.display(q)

    def getGeometryObjectNodeName(
        self, geometry_object, geometry_type, create_groups=False
    ):
        """
        Find the node corresponding to a GeometryObject (Gepetto-GUI style)
        """
        type_str = (
            "collision" if geometry_type == pin.GeometryType.COLLISION else "visual"
        )
        names = geometry_object.name.split("/")

        if len(names) == 1:
            names = [self.viewerRootNodeName.split("/")[-1], names[0]]

        names = [*names, type_str]
        res = self.viewerRootNodeName
        for n in names:
            res += "/" + n

        if create_groups:
            self._create_hierarchy_nodes(names)

        return res

    def _create_hierarchy_nodes(self, names):
        """
        Create intermediate scene nodes to build the hierarchical structure
        """
        frame_path = self.viewerRootNodeName

        if frame_path not in self.viser_frames:
            self.viser_frames[frame_path] = self.viewer.scene.add_frame(
                frame_path, show_axes=False
            )

        for n in names[:-1]:
            frame_path = frame_path + "/" + n

            if frame_path not in self.viser_frames:
                self.viser_frames[frame_path] = self.viewer.scene.add_frame(
                    frame_path, show_axes=False
                )

    def _get_visual_batch_parent(self, geometry_object):
        """Return the hierarchy prefix used to place a visual batch."""
        names = geometry_object.name.split("/")
        if len(names) == 1:
            parent_names = [self.viewerRootNodeName.split("/")[-1]]
        else:
            parent_names = names[:-1]

        parent_path = self.viewerRootNodeName
        for name in parent_names:
            parent_path += "/" + name
        return parent_path, parent_names

    def _is_geometry_static(self, geometry_object):
        """Return whether a geometry is attached to the universe joint."""
        return getattr(geometry_object, "parentJoint", None) == 0

    def start(self, host="localhost", port=8000, open=True, new_server=False):
        """Start the viewer, load the robot model, and open the browser.

        This is the recommended way to initialize the viewer:
            viewer = Viewer(robot)
            viewer.start()

        Args:
            host: Server hostname (default: localhost)
            port: Server port (default: 8000)
            open: Open browser automatically (default: True)
            new_server: Force a new ViserServer on a new port (default: False)
        """
        self.initViewer(
            open=open, loadModel=True, host=host, port=port, new_server=new_server
        )

    @staticmethod
    def _reset_gui(gui):
        """Reset viser GUI controls, including tab groups."""
        root_container = getattr(gui, "_container_handle_from_uuid", {}).get("root")
        if root_container is None or not hasattr(root_container, "_children"):
            gui.reset()
            return

        while root_container._children:
            handle = next(iter(root_container._children.values()))
            tab_handles = getattr(handle, "_tab_handles", None)
            if tab_handles is not None:
                # Viser marks tab groups removed before removing their tabs.
                for tab in tuple(tab_handles):
                    tab.remove()
            handle.remove()

        while getattr(gui, "_modal_handle_from_uuid", {}):
            next(iter(gui._modal_handle_from_uuid.values())).close()
        while getattr(gui, "_command_handle_from_uuid", {}):
            next(iter(gui._command_handle_from_uuid.values())).remove()

    def initViewer(
        self,
        viewer=None,
        open=False,
        loadModel=False,
        host="localhost",
        port=8000,
        new_server=False,
    ):
        """
        Start a new Viser server and client.

        By default, all Viewer instances share the same ViserServer so the
        browser URL (port) stays the same.  Pass ``new_server=True`` to force
        a separate server on a new port (useful for side-by-side views).

        Args:
            viewer: An existing ViserServer instance, or None.
            open: Open a browser tab automatically.
            loadModel: Load the robot model immediately.
            host: Server hostname.
            port: Server port (only used for the first server).
            new_server: If True, always create a new ViserServer on a new port.
        """
        if (viewer is not None) and (not isinstance(viewer, viser.ViserServer)):
            raise RuntimeError(
                "'viewer' argument must be None or a valid ViserServer instance."
            )

        if viewer is not None:
            self.viewer = viewer
        elif new_server:
            self.viewer = viser.ViserServer(host=host, port=int(port))
        elif Viewer._shared_server is not None:
            self.viewer = Viewer._shared_server
            # Clear previous scene and GUI so the new model loads cleanly
            self.viewer.scene.reset()
            self._reset_gui(self.viewer.gui)
        else:
            self.viewer = viser.ViserServer(host=host, port=int(port))
            Viewer._shared_server = self.viewer
        self.displayShadows(self._display.shadows)

        if open:
            import webbrowser

            webbrowser.open(f"http://{self.viewer.get_host()}:{self.viewer.get_port()}")
            while len(self.viewer.get_clients()) == 0:
                time.sleep(0.1)

        if loadModel:
            self.loadViewerModel()

    def loadViewerModel(
        self,
        rootNodeName="pinocchio",
        collision_color=None,
        visual_color=None,
        frame_axis_length=0.1,
        frame_axis_radius=0.003,
    ):
        """Load the robot in a Viser viewer with Gepetto-GUI style hierarchy."""
        if self._scene_frames_root is not None:
            self.clearSceneFrames()
        self.viewerRootNodeName = rootNodeName
        self._viewer_initialized = True
        self._visual_geometry_frames = []
        self._visual_batched_geometry_frames = []
        self._visual_display_handles = []
        self._collision_geometry_frames = []
        self._node_to_geom_info = {}
        self._large_meshes = []
        self._contact_surface_frames = {}
        self._contact_surface_joints = {}
        self._contact_surfaces_root = None
        self._landmarks = {}
        self._scene_frames = {}
        self._scene_frames_root = None
        self._scene_frame_tree_root = None
        self._scene_frame_tree_children = []
        self._scene_frame_tree_folders = {}
        self._scene_frame_tree_toggles = {}
        self._scene_frame_tree_folder_targets = {}
        self._scene_frame_tree_folder_toggles = {}
        self._selection = _SelectionState()
        self.scene_frame_filter = None
        self.clearTrajectories()
        self._display.contact_surfaces = False
        self._frame_groups = {}
        self._frame_axes_length = float(frame_axis_length)
        self._frame_axes_radius = float(frame_axis_radius)
        self.frame_focus_dropdown = None
        self._frame_focus_targets = {}
        self._frame_focus_labels = {}
        self._focused_frame_checkbox = None
        self._selection_name_text = None
        self._selection_type_text = None
        self._focus_button = None

        # Create root frame
        if rootNodeName not in self.viser_frames:
            self.viser_frames[rootNodeName] = self.viewer.scene.add_frame(
                rootNodeName, show_axes=False
            )

        # Load visual model
        if (visual_color is not None) and (len(visual_color) != 4):
            raise RuntimeError("visual_color must have 4 elements for RGBA.")
        if self.visual_model is not None:
            self._load_visual_geometry_objects(visual_color)
        self.displayVisuals(True)

        # Load collision model
        if (collision_color is not None) and (len(collision_color) != 4):
            raise RuntimeError("collision_color must have 4 elements for RGBA.")
        if self.collision_model is not None:
            for collision in self.collision_model.geometryObjects:
                self.loadViewerGeometryObject(
                    collision, pin.GeometryType.COLLISION, collision_color
                )
        self.displayCollisions(
            self.collision_model is not None and self.visual_model is None
        )

        self.framesRootNodeName = rootNodeName + "/frames"
        self.framesRootFrame = self.viewer.scene.add_frame(
            self.framesRootNodeName, show_axes=False, visible=True
        )

        # Group frames by type for selective display in scene tree.
        frames_by_group = {}
        for frame_id, frame in enumerate(self.model.frames):
            group = _FRAME_TYPE_GROUPS.get(frame.type, "other")
            frames_by_group.setdefault(group, []).append((frame_id, frame.name))

        for group, frames in sorted(frames_by_group.items()):
            group_path = self.framesRootNodeName + "/" + group
            self.viser_frames[group_path] = self.viewer.scene.add_frame(
                group_path, show_axes=False
            )
            self._add_frame_group(
                group, group_path, frames, frame_axis_length, frame_axis_radius
            )

        # Auto-load contact surfaces if the robot supports them
        if hasattr(self._robot, "contactSurfaces"):
            self.loadContactSurfaces(self._robot)

        # Add display controls
        self._create_display_controls()

    def _add_frame_group(
        self, group, group_path, frames, frame_axis_length, frame_axis_radius
    ):
        """Create one add_frame leaf node per frame, toggleable from the scene tree."""
        handles = []
        frame_ids = []
        for frame_id, frame_name in frames:
            parts = frame_name.split("/")
            for depth in range(1, len(parts)):
                intermediate_path = group_path + "/" + "/".join(parts[:depth])
                if intermediate_path not in self.viser_frames:
                    self.viser_frames[intermediate_path] = self.viewer.scene.add_frame(
                        intermediate_path, show_axes=False
                    )
            node_name = f"{group_path}/{frame_name}"
            handle = self.viewer.scene.add_frame(
                node_name,
                show_axes=True,
                axes_length=frame_axis_length,
                axes_radius=frame_axis_radius,
                visible=False,
            )
            self.viser_frames[node_name] = handle
            handles.append(handle)
            frame_ids.append(frame_id)
            self._register_individual_frame_click_callback(handle, frame_id)

        state = _FrameGroupState(
            group=group,
            frame_ids=frame_ids,
            handles=handles,
        )
        self._frame_groups[group] = state

    def _create_display_controls(self):
        """Create GUI controls for display options."""
        tab_group = self.viewer.gui.add_tab_group()

        with tab_group.add_tab("Frames", icon=viser.Icon.FRAME):
            self._create_frame_controls()

        with tab_group.add_tab("Path Player"):
            self._create_path_player()

        with tab_group.add_tab("Trajectory"):
            self._create_trajectory_controls()

        with tab_group.add_tab("Graph"):
            self._create_graph_viewer_controls()

        with tab_group.add_tab("Display"):
            self._create_visibility_toggles()

    def _create_selection_panel(self):
        """Create GUI panel for displaying selected object info."""
        selection_folder = self.viewer.gui.add_folder(
            "Focused Frame", expand_by_default=True
        )

        with selection_folder:
            self.frame_focus_dropdown = self.viewer.gui.add_dropdown(
                "Target", options=["None"], initial_value="None"
            )
            self._refresh_frame_focus_options()
            self._selection_name_text = self.viewer.gui.add_markdown("*None*")
            self._selection_type_text = self.viewer.gui.add_markdown("")
            self._focus_button = self.viewer.gui.add_button(
                "Focus Selected", icon=viser.Icon.FOCUS, disabled=True
            )
            self._focused_frame_checkbox = self.viewer.gui.add_checkbox(
                "Show Frame", initial_value=False, disabled=True
            )

        @self.frame_focus_dropdown.on_update
        def _on_focus_target_update(event):
            if event.client is None:
                return
            target = self._frame_focus_targets.get(event.target.value)
            if target is None:
                self._deselect()
                return
            self._set_scene_selection(target)
            self._focus_scene_target(target)

        @self._focus_button.on_click
        def _on_focus_click(_):
            self._focus_selected()

        @self._focused_frame_checkbox.on_update
        def _on_focused_frame_update(event):
            target = self._selection.node_name
            if target is None or event.target.value == self.hasSceneFrame(target):
                return
            self._set_scene_frame_targets_visibility((target,), event.target.value)

    def _create_path_player(self):
        """Create the path player GUI controls (always visible)."""
        self.path_dropdown = self.viewer.gui.add_dropdown(
            "Path", options=["None"], initial_value="None"
        )

        self.path_slider = self.viewer.gui.add_slider(
            "Position (s)",
            min=0.0,
            max=1.0,
            step=0.001,
            initial_value=0.0,
        )

        self.play_button = self.viewer.gui.add_button("Play")
        self.stop_button = self.viewer.gui.add_button("Stop")

        self.speed_slider = self.viewer.gui.add_slider(
            "Speed", min=0.1, max=10.0, step=0.1, initial_value=1.0
        )

        self.fps_slider = self.viewer.gui.add_slider(
            "Target FPS", min=10, max=120, step=5, initial_value=60
        )

        @self.path_dropdown.on_update
        def _on_path_select(event):
            if event.client is not None:
                self._select_path(self.path_dropdown.value)

        @self.path_slider.on_update
        def _on_slider_update(_):
            if (
                not self._path_player.update_lock
                and not self._path_player.playing
                and self._path_player.current is not None
            ):
                q, success = self._path_player.current.eval(self.path_slider.value)
                if success:
                    self.display(q)

        @self.play_button.on_click
        def _on_play_click(_):
            if self._path_player.current is not None and not self._path_player.playing:
                self._path_player.playing = True
                self._start_path_animation()

        @self.stop_button.on_click
        def _on_stop_click(_):
            self._path_player.playing = False

    def _create_trajectory_controls(self):
        """Create GUI controls for plotting frame trajectories."""
        frame_options = self._trajectory_frame_options("")
        self._trajectory_frame_option_ids = {
            option: frame_id for option, frame_id in frame_options
        }
        initial_frame = frame_options[0][0] if frame_options else "None"

        with self.viewer.gui.add_folder("Frame"):
            self.trajectory_frame_filter = self.viewer.gui.add_text(
                "Search", initial_value="", hint="Filter frames by name"
            )
            self.trajectory_frame_dropdown = self.viewer.gui.add_dropdown(
                "Frame",
                options=[option for option, _ in frame_options] or ["None"],
                initial_value=initial_frame,
            )

        with self.viewer.gui.add_folder("Draw"):
            self.trajectory_path_dropdown = self.viewer.gui.add_dropdown(
                "Path",
                options=["None"],
                initial_value="None",
                hint="Source path for new trajectories",
            )
            self.trajectory_samples_slider = self.viewer.gui.add_slider(
                "Samples",
                min=2,
                max=1000,
                step=1,
                initial_value=200,
            )
            self.trajectory_line_width_slider = self.viewer.gui.add_slider(
                "Line Width",
                min=1,
                max=10,
                step=0.5,
                initial_value=3,
            )
            self.plot_frame_trajectory_button = self.viewer.gui.add_button("Plot Frame")
            self.plot_selected_trajectory_button = self.viewer.gui.add_button(
                "Plot Selected"
            )
            self.plot_all_trajectories_button = self.viewer.gui.add_button(
                "Plot All Paths", hint="Plot this frame for every loaded path"
            )
            self.clear_trajectories_button = self.viewer.gui.add_button(
                "Clear Trajectories"
            )
            self._trajectory_status_text = self.viewer.gui.add_markdown("")

        self._trajectory_list_folder = self.viewer.gui.add_folder("Trajectories")

        @self.trajectory_frame_filter.on_update
        def _on_frame_filter_update(_):
            self._refresh_trajectory_frame_dropdown()

        @self.plot_frame_trajectory_button.on_click
        def _on_plot_frame_trajectory_click(_):
            frame_id = self._trajectory_selected_frame_id()
            if frame_id is None:
                self._set_trajectory_status("Trajectory: select a frame")
                return
            self.plotFrameTrajectory(
                frame_id,
                path=(
                    self.trajectory_path_dropdown.value
                    if self._path_player.paths
                    else None
                ),
                samples=int(self.trajectory_samples_slider.value),
                line_width=float(self.trajectory_line_width_slider.value),
            )

        @self.plot_selected_trajectory_button.on_click
        def _on_plot_selected_trajectory_click(_):
            self.plotSelectedTrajectory(
                path=(
                    self.trajectory_path_dropdown.value
                    if self._path_player.paths
                    else None
                ),
                samples=int(self.trajectory_samples_slider.value),
                line_width=float(self.trajectory_line_width_slider.value),
            )

        @self.plot_all_trajectories_button.on_click
        def _on_plot_all_click(_):
            frame_id = self._trajectory_selected_frame_id()
            if frame_id is None:
                self._set_trajectory_status("Trajectory: select a frame")
                return
            self.plotFrameTrajectories(
                frame_id,
                samples=int(self.trajectory_samples_slider.value),
                line_width=float(self.trajectory_line_width_slider.value),
            )

        @self.clear_trajectories_button.on_click
        def _on_clear_trajectories_click(_):
            self.clearTrajectories()

    def _trajectory_frame_options(self, pattern):
        pattern = pattern.strip().lower()
        options = []
        for frame_id, frame in enumerate(self.model.frames):
            group = _FRAME_TYPE_GROUPS.get(frame.type, "other")
            option = f"{frame_id}: {frame.name} ({group})"
            if pattern and pattern not in option.lower():
                continue
            options.append((option, frame_id))
        return options

    def _trajectory_selected_frame_id(self):
        if not hasattr(self, "trajectory_frame_dropdown"):
            return self._selection.frame_id
        option = self.trajectory_frame_dropdown.value
        return self._trajectory_frame_option_ids.get(option)

    def _refresh_trajectory_frame_dropdown(self):
        selected_frame_id = self._trajectory_selected_frame_id()
        frame_options = self._trajectory_frame_options(
            self.trajectory_frame_filter.value
        )
        if not frame_options:
            self._trajectory_frame_option_ids = {"None": None}
            self.trajectory_frame_dropdown.options = ["None"]
            self.trajectory_frame_dropdown.value = "None"
            return

        self._trajectory_frame_option_ids = {
            option: frame_id for option, frame_id in frame_options
        }
        self.trajectory_frame_dropdown.options = [option for option, _ in frame_options]
        for option, frame_id in frame_options:
            if frame_id == selected_frame_id:
                self.trajectory_frame_dropdown.value = option
                return
        self.trajectory_frame_dropdown.value = frame_options[0][0]

    def _set_trajectory_frame_selection(self, frame_id):
        if not hasattr(self, "trajectory_frame_dropdown"):
            return
        for option, option_frame_id in self._trajectory_frame_option_ids.items():
            if option_frame_id == frame_id:
                self.trajectory_frame_dropdown.value = option
                return

    def _create_frame_controls(self):
        """Create GUI controls for scene frames."""
        self._create_selection_panel()

        clear_scene_frames_button = self.viewer.gui.add_button(
            "Hide All Frames", icon=viser.Icon.EYE_OFF
        )

        with self.viewer.gui.add_folder("Frame Options", expand_by_default=True):
            frame_axes_length_slider = self.viewer.gui.add_slider(
                "Axes Length",
                min=min(0.005, self._frame_axes_length),
                max=max(1.0, self._frame_axes_length),
                step=0.005,
                initial_value=self._frame_axes_length,
            )
            frame_axes_radius_slider = self.viewer.gui.add_slider(
                "Axes Radius",
                min=min(0.001, self._frame_axes_radius),
                max=max(0.05, self._frame_axes_radius),
                step=0.001,
                initial_value=self._frame_axes_radius,
            )
            frame_rate_slider = self.viewer.gui.add_slider(
                "Frame FPS",
                min=0,
                max=120,
                step=5,
                initial_value=self._playback_update_rates.frames_fps,
            )

        self.scene_frame_filter = self.viewer.gui.add_text(
            "Search", initial_value="", hint="Filter scene items by path"
        )

        self._scene_frame_tree_root = self.viewer.gui.add_folder(
            "Scene Tree", expand_by_default=True
        )
        self._rebuild_scene_frame_tree()

        def _update_frame_axes(_):
            self._frame_axes_length = frame_axes_length_slider.value
            self._frame_axes_radius = frame_axes_radius_slider.value
            handles = [
                handle
                for group_state in self._frame_groups.values()
                for handle in group_state.handles
            ]
            handles.extend(state.handle for state in self._scene_frames.values())
            for handle in handles:
                handle.axes_length = self._frame_axes_length
                handle.axes_radius = self._frame_axes_radius

        frame_axes_length_slider.on_update(_update_frame_axes)
        frame_axes_radius_slider.on_update(_update_frame_axes)

        @frame_rate_slider.on_update
        def _on_frame_rate_update(_):
            self.setPlaybackUpdateRates(frames=frame_rate_slider.value)

        @self.scene_frame_filter.on_update
        def _on_scene_frame_filter_update(_):
            self._filter_scene_frame_tree(self.scene_frame_filter.value)

        @clear_scene_frames_button.on_click
        def _on_clear_scene_frames_click(_):
            self.clearSceneFrames()

    def _scene_frame_targets(self, pattern):
        tokens = pattern.strip().lower().split()
        targets = []

        for node_name, geom_info in sorted(self._node_to_geom_info.items()):
            text = f"{geom_info.get('type')} {node_name}".lower()
            if tokens and not all(token in text for token in tokens):
                continue
            targets.append(node_name)

        if self.framesRootNodeName is not None:
            for frame_id, frame in enumerate(self.model.frames):
                group = _FRAME_TYPE_GROUPS.get(frame.type, "other")
                target_name = self._frame_target_name(frame_id)
                text = f"frame {frame_id} {frame.name} {group} {target_name}".lower()
                if tokens and not all(token in text for token in tokens):
                    continue
                targets.append(target_name)

        return targets

    def _frame_focus_option(self, target_name):
        option = "/".join(self._scene_frame_tree_parts(target_name))
        frame_id = self._frame_target_id(target_name)
        return option if frame_id is None else f"{option} [{frame_id}]"

    def _refresh_frame_focus_options(self):
        if self.frame_focus_dropdown is None:
            return

        items = sorted(
            (
                self._frame_focus_option(target_name),
                target_name,
            )
            for target_name in set(self._scene_frame_targets(""))
        )
        self._frame_focus_targets = dict(items)
        self._frame_focus_labels = {
            target_name: option for option, target_name in items
        }
        self.frame_focus_dropdown.options = ["None", *self._frame_focus_targets]
        self.frame_focus_dropdown.value = self._frame_focus_labels.get(
            self._selection.node_name, "None"
        )

    def _scene_frame_tree_parts(self, target_name):
        frame_id = self._frame_target_id(target_name)
        if frame_id is None:
            return target_name.strip("/").split("/")

        frame = self.model.frames[frame_id]
        group = _FRAME_TYPE_GROUPS.get(frame.type, "other")
        return [
            *self.framesRootNodeName.strip("/").split("/"),
            group,
            *frame.name.split("/"),
        ]

    def _set_model_frame_visibility(self, target_name, frame_id, visibility):
        handle = self._frame_handle(frame_id)
        handle.visible = visibility
        landmark = self._landmarks.get(target_name)
        if landmark is not None:
            if landmark.transform_handle is not None:
                landmark.transform_handle.visible = visibility
            landmark.handle.visible = visibility
        return handle

    def _set_scene_frame_targets_visibility(self, targets, visibility):
        model_handles = []
        overlay_targets = []
        for target_name in targets:
            frame_id = self._frame_target_id(target_name)
            shown = (
                self._frame_handle(frame_id).visible
                if frame_id is not None
                else target_name in self._scene_frames
            )
            if shown == visibility:
                continue
            if frame_id is None:
                overlay_targets.append(target_name)
                continue
            handle = self._set_model_frame_visibility(target_name, frame_id, visibility)
            if visibility:
                handle.axes_length = self._frame_axes_length
                handle.axes_radius = self._frame_axes_radius
            model_handles.append(handle)

        if visibility and model_handles:
            self.updateFrames()
        overlay_states = []
        for target_name in overlay_targets:
            if visibility:
                overlay_states.append(
                    self._add_scene_frame_overlay(
                        target_name,
                        self._frame_axes_length,
                        self._frame_axes_radius,
                    )
                )
            else:
                self._remove_scene_frame_overlay(target_name)
        self._update_overlays(overlay_states)
        self._update_scene_frame_tree_toggles()
        self._update_selection_panel()

    def _add_scene_frame_tree_folder_toggle(self, folder, folder_name):
        targets = self._scene_frame_tree_folder_targets[folder_name]
        shown = all(self.hasSceneFrame(target) for target in targets)
        prefix = f"{folder_name}/" if folder_name else ""
        has_nested_folders = any(
            name != folder_name and (not folder_name or name.startswith(prefix))
            for name in self._scene_frame_tree_folder_targets
        )
        label = "Show All Children" if has_nested_folders else "Show All"
        with folder:
            toggle = self.viewer.gui.add_checkbox(
                label,
                initial_value=shown,
                hint="Show or hide all descendant frames recursively",
            )
        self._scene_frame_tree_folder_toggles[folder_name] = toggle

        def _toggle_scene_frame_folder(event, children=targets):
            if event.client is None:
                return
            shown = all(self.hasSceneFrame(target) for target in children)
            if event.target.value == shown:
                return
            self._set_scene_frame_targets_visibility(children, event.target.value)

        toggle.on_update(_toggle_scene_frame_folder)
        return toggle

    def _rebuild_scene_frame_tree(self):
        if self._scene_frame_tree_root is None:
            return

        for handle in self._scene_frame_tree_children:
            handle.remove()
        self._scene_frame_tree_children = []
        self._scene_frame_tree_folders = {}
        self._scene_frame_tree_toggles = {}
        self._scene_frame_tree_folder_targets = {}
        self._scene_frame_tree_folder_toggles = {}

        target_names = sorted(set(self._scene_frame_targets("")))
        parts_by_target = {
            target_name: self._scene_frame_tree_parts(target_name)
            for target_name in target_names
        }
        folder_targets = {"": target_names}
        for target_name, parts in parts_by_target.items():
            for depth in range(1, len(parts)):
                folder_name = "/".join(parts[:depth])
                folder_targets.setdefault(folder_name, []).append(target_name)
        branch_paths = set(folder_targets)
        for target_name, parts in parts_by_target.items():
            branch_name = "/".join(parts)
            if branch_name in branch_paths:
                folder_targets[branch_name].append(target_name)
        self._scene_frame_tree_folder_targets = {
            folder_name: tuple(sorted(targets))
            for folder_name, targets in folder_targets.items()
        }
        if target_names:
            toggle = self._add_scene_frame_tree_folder_toggle(
                self._scene_frame_tree_root, ""
            )
            self._scene_frame_tree_children.append(toggle)

        for target_name in target_names:
            parts = parts_by_target[target_name]
            branch_name = "/".join(parts)
            is_branch = branch_name in branch_paths
            parent = self._scene_frame_tree_root
            folder_parts = parts if is_branch else parts[:-1]
            for depth, part in enumerate(folder_parts):
                folder_name = "/".join(parts[: depth + 1])
                folder = self._scene_frame_tree_folders.get(folder_name)
                if folder is None:
                    with parent:
                        folder = self.viewer.gui.add_folder(
                            part, expand_by_default=depth == 0
                        )
                    self._scene_frame_tree_folders[folder_name] = folder
                    self._add_scene_frame_tree_folder_toggle(folder, folder_name)
                    if depth == 0:
                        self._scene_frame_tree_children.append(folder)
                parent = folder

            shown = self.hasSceneFrame(target_name)
            with parent:
                toggle = self.viewer.gui.add_checkbox(
                    "Show Frame" if is_branch else parts[-1],
                    initial_value=shown,
                    hint=f"Show or hide frame: {target_name}",
                )
            if len(parts) == 1 and not is_branch:
                self._scene_frame_tree_children.append(toggle)
            self._scene_frame_tree_toggles[target_name] = toggle

            def _toggle_scene_frame(event, target=target_name):
                if event.client is None:
                    return
                shown = self.hasSceneFrame(target)
                if event.target.value == shown:
                    return
                self._set_scene_frame_targets_visibility((target,), event.target.value)
                if event.target.value:
                    self._set_scene_selection(target)
                    self._focus_scene_target(target, refresh=False)

            toggle.on_update(_toggle_scene_frame)

        self._refresh_frame_focus_options()
        self._filter_scene_frame_tree(self.scene_frame_filter.value)

    def _filter_scene_frame_tree(self, pattern):
        if not self._scene_frame_tree_toggles:
            return

        matches = set(self._scene_frame_targets(pattern))
        visible_folders = set()
        for target_name, toggle in self._scene_frame_tree_toggles.items():
            visible = target_name in matches
            if toggle.visible != visible:
                toggle.visible = visible
            if visible:
                parts = self._scene_frame_tree_parts(target_name)
                visible_folders.update(
                    "/".join(parts[:depth]) for depth in range(1, len(parts) + 1)
                )
        for folder_name, folder in self._scene_frame_tree_folders.items():
            visible = folder_name in visible_folders
            if folder.visible != visible:
                folder.visible = visible

    def _update_scene_frame_tree_toggles(self, target_name=None):
        toggles = self._scene_frame_tree_toggles.items()
        if target_name is not None:
            toggle = self._scene_frame_tree_toggles.get(target_name)
            toggles = () if toggle is None else ((target_name, toggle),)
        for name, toggle in toggles:
            shown = self.hasSceneFrame(name)
            if toggle.value != shown:
                toggle.value = shown

        folder_toggles = self._scene_frame_tree_folder_toggles.items()
        if target_name is not None:
            parts = self._scene_frame_tree_parts(target_name)
            folder_names = [
                "",
                *("/".join(parts[:depth]) for depth in range(1, len(parts) + 1)),
            ]
            folder_toggles = (
                (folder_name, self._scene_frame_tree_folder_toggles[folder_name])
                for folder_name in folder_names
                if folder_name in self._scene_frame_tree_folder_toggles
            )
        for folder_name, toggle in folder_toggles:
            targets = self._scene_frame_tree_folder_targets[folder_name]
            shown = all(self.hasSceneFrame(target) for target in targets)
            if toggle.value != shown:
                toggle.value = shown

    def _register_click_callback(self, handle, node_name):
        """Register a click callback on a mesh handle for selection."""

        @handle.on_click
        def _on_mesh_click(_):
            self._select_node(node_name)

    def _register_mesh_click(self, handle, triangles, register):
        """Register a click callback, or defer it if the mesh is large."""
        if triangles > CLICKABLE_TRIANGLE_LIMIT:
            self._large_meshes.append((handle, register))
            if not self._display.large_mesh_clicks:
                return
        register()

    def _register_individual_frame_click_callback(self, handle, frame_id):
        """Register a click callback on an individual frame handle."""
        node_name = self._frame_target_name(frame_id)

        @handle.on_click
        def _on_frame_click(_):
            if self._selection.node_name == node_name:
                self._deselect()
                return
            self._set_scene_selection(node_name)

    def _register_batched_geometry_click_callback(self, batch):
        """Register a click callback on a batched geometry handle."""

        @batch.handle.on_click
        def _on_batched_geometry_click(event):
            instance_index = event.instance_index
            if instance_index is None or instance_index >= len(batch.entries):
                return
            self._select_node(batch.entries[instance_index].node_name)

    def _select_node(self, node_name):
        """Select or deselect a scene node."""
        if self._selection.node_name == node_name:
            self._deselect()
            return

        self._set_scene_selection(node_name)

    def _set_scene_selection(self, node_name):
        """Select a scene item without toggling the current selection."""
        target_name = self._resolve_scene_frame_target(node_name)
        if target_name is None:
            self._deselect()
            return

        frame_id = self._frame_target_id(target_name)
        if frame_id is None:
            geom_info = self._node_to_geom_info.get(target_name, {})
            self._selection.geom_name = geom_info.get("name")
            self._selection.geom_type = geom_info.get("type")
        else:
            frame = self.model.frames[frame_id]
            self._selection.geom_name = frame.name
            self._selection.geom_type = "frame"
            self._set_trajectory_frame_selection(frame_id)

        self._selection.node_name = target_name
        self._selection.frame_id = frame_id
        self._update_selection_panel()

    def _deselect(self):
        """Clear the current selection."""
        self._selection.node_name = None
        self._selection.geom_name = None
        self._selection.geom_type = None
        self._selection.frame_id = None
        self._update_selection_panel()

    def _update_selection_panel(self):
        """Update the selection info panel GUI."""
        if self._selection.geom_name is not None:
            selected_name = f"**{self._selection.geom_name}**"
            geom_type = self._selection.geom_type
            selected_type = f"Type: {geom_type}"
        else:
            selected_name = "*None*"
            selected_type = ""

        if self._selection_name_text is not None:
            self._selection_name_text.content = selected_name
            self._selection_type_text.content = selected_type

        if self.frame_focus_dropdown is not None:
            option = self._frame_focus_labels.get(self._selection.node_name, "None")
            if self.frame_focus_dropdown.value != option:
                self.frame_focus_dropdown.value = option

        selected = self._selection.node_name is not None
        if self._focus_button is not None:
            self._focus_button.disabled = not selected
        if self._focused_frame_checkbox is not None:
            shown = selected and self.hasSceneFrame(self._selection.node_name)
            self._focused_frame_checkbox.disabled = not selected
            if self._focused_frame_checkbox.value != shown:
                self._focused_frame_checkbox.value = shown

    def _resolve_landmark_target(self, linkname):
        if linkname is None:
            return None

        name = str(linkname).strip("/")
        candidates = [str(linkname), name]
        if self.viewerRootNodeName is not None and not name.startswith(
            self.viewerRootNodeName + "/"
        ):
            candidates.append(f"{self.viewerRootNodeName}/{name}")

        for candidate in candidates:
            if (
                candidate in self.viser_frames
                or candidate in self._node_to_geom_info
                or self._frame_target_id(candidate) is not None
            ):
                return candidate
        return None

    def _frame_target_id(self, node_name):
        if self.framesRootNodeName is None:
            return None
        if not node_name.startswith(self.framesRootNodeName + "/"):
            return None
        relative_name = node_name[len(self.framesRootNodeName) + 1 :]
        if "/" not in relative_name:
            return None
        _, frame_name = relative_name.split("/", 1)
        frame_id_text, separator, _ = frame_name.partition(":")
        if not separator:
            return None
        if not frame_id_text.isdigit():
            return None
        frame_id = int(frame_id_text)
        if frame_id >= len(self.model.frames):
            return None
        return frame_id if node_name == self._frame_target_name(frame_id) else None

    def _geometry_overlay_state(self, target_name):
        geom_info = self._node_to_geom_info.get(target_name)
        if geom_info is None:
            return None

        geometry_type = geom_info.get("geometry_type")
        geom_name = geom_info.get("name")
        if geometry_type not in (pin.GeometryType.VISUAL, pin.GeometryType.COLLISION):
            return None
        geom_model = (
            self.collision_model
            if geometry_type == pin.GeometryType.COLLISION
            else self.visual_model
        )
        if geom_model is None or geom_name is None:
            return None

        geom_id = geom_model.getGeometryId(geom_name)
        geometry_object = geom_model.geometryObjects[geom_id]
        return {
            "geometry_type": geometry_type,
            "geom_id": geom_id,
            "is_static": self._is_geometry_static(geometry_object),
        }

    def _frame_target_name(self, frame_id):
        frame = self.model.frames[frame_id]
        group = _FRAME_TYPE_GROUPS.get(frame.type, "other")
        safe_name = frame.name.replace("/", ".")
        return f"{self.framesRootNodeName}/{group}/{frame_id}:{safe_name}"

    def _frame_handle(self, frame_id):
        frame = self.model.frames[frame_id]
        group = _FRAME_TYPE_GROUPS.get(frame.type, "other")
        return self.viser_frames[f"{self.framesRootNodeName}/{group}/{frame.name}"]

    def _model_frame_targets(self, name):
        frame_ids = {
            frame_id
            for frame_id, frame in enumerate(self.model.frames)
            if not isinstance(name, int) and frame.name == name
        }
        try:
            frame_ids.add(int(name))
        except (TypeError, ValueError):
            pass
        return {
            self._frame_target_name(frame_id)
            for frame_id in frame_ids
            if 0 <= frame_id < len(self.model.frames)
        }

    def _resolve_scene_frame_target(self, target):
        if target is None:
            return None
        if isinstance(target, int):
            matches = self._model_frame_targets(target)
            return next(iter(matches)) if len(matches) == 1 else None

        name = str(target).strip()
        if not name:
            return None

        stripped = name.strip("/")
        candidates = [name, stripped]
        if self.viewerRootNodeName is not None and not stripped.startswith(
            self.viewerRootNodeName + "/"
        ):
            candidates.append(f"{self.viewerRootNodeName}/{stripped}")

        for candidate in candidates:
            if candidate in self._node_to_geom_info:
                return candidate
            frame_id = self._frame_target_id(candidate)
            if frame_id is not None:
                return self._frame_target_name(frame_id)

        matches = {
            node_name
            for node_name, geom_info in self._node_to_geom_info.items()
            if geom_info.get("name") in candidates
        }
        matches.update(self._model_frame_targets(stripped))
        return next(iter(matches)) if len(matches) == 1 else None

    def _overlay_state_kwargs(self, target_name):
        frame_id = self._frame_target_id(target_name)
        if frame_id is not None:
            return {"frame_id": frame_id}

        geometry_state = self._geometry_overlay_state(target_name)
        if geometry_state is not None:
            return geometry_state

        joint_name = self._contact_surface_joints.get(target_name)
        if joint_name is not None:
            return {
                "contact_joint_name": joint_name,
                "is_static": joint_name == "universe",
            }
        return {}

    def _add_scene_frame_overlay(self, target_name, axes_length, axes_radius):
        root_name = self._scene_frames_root_name
        if self._scene_frames_root is None:
            self._scene_frames_root = self.viewer.scene.add_frame(
                root_name, show_axes=False
            )
            self.viser_frames[root_name] = self._scene_frames_root

        node_name = root_name + "/" + quote(target_name, safe="")
        handle = self.viewer.scene.add_frame(
            node_name,
            axes_length=axes_length,
            axes_radius=axes_radius,
            visible=True,
        )
        self.viser_frames[node_name] = handle
        state = _OverlayState(
            target_name=target_name,
            node_name=node_name,
            handle=handle,
            transform_handle=handle,
            **self._overlay_state_kwargs(target_name),
        )
        self._scene_frames[target_name] = state
        return state

    def _remove_scene_frame_overlay(self, target_name):
        state = self._scene_frames.pop(target_name, None)
        if state is None:
            return False
        self.viser_frames.pop(state.node_name, None)
        state.handle.remove()
        if not self._scene_frames and self._scene_frames_root is not None:
            self.viser_frames.pop(self._scene_frames_root_name, None)
            self._scene_frames_root.remove()
            self._scene_frames_root = None
        return True

    def addSceneFrame(self, target, size=0.05):
        """Add an explicit coordinate frame overlay on a scene item."""
        if not self._viewer_initialized:
            if hasattr(self, "viewer") and self.viewer is not None:
                self.loadViewerModel()
            else:
                self.initViewer(loadModel=True)

        target_name = self._resolve_scene_frame_target(target)
        if target_name is None:
            return False

        size = float(size)
        axes_radius = max(0.001, size * 0.04)
        frame_id = self._frame_target_id(target_name)
        if frame_id is not None:
            handle = self._set_model_frame_visibility(target_name, frame_id, True)
            handle.axes_length = size
            handle.axes_radius = axes_radius
            self.updateFrames()
            self._update_scene_frame_tree_toggles(target_name)
            self._update_selection_panel()
            return True

        state = self._scene_frames.get(target_name)
        if state is None:
            state = self._add_scene_frame_overlay(target_name, size, axes_radius)
        else:
            state.handle.axes_length = size
            state.handle.axes_radius = axes_radius
        self._update_overlays([state])
        self._update_scene_frame_tree_toggles(target_name)
        self._update_selection_panel()
        return True

    def deleteSceneFrame(self, target):
        target_name = self._resolve_scene_frame_target(target)
        if target_name is None:
            target_name = str(target)
            target_exists = False
        else:
            target_exists = True

        frame_id = self._frame_target_id(target_name)
        if frame_id is not None:
            self._set_model_frame_visibility(target_name, frame_id, False)
            self._update_scene_frame_tree_toggles(target_name)
            self._update_selection_panel()
            return True

        if not self._remove_scene_frame_overlay(target_name):
            self._update_selection_panel()
            return target_exists

        self._update_scene_frame_tree_toggles(target_name)
        self._update_selection_panel()
        return True

    def removeSceneFrame(self, target):
        return self.deleteSceneFrame(target)

    def hasSceneFrame(self, target):
        target_name = self._resolve_scene_frame_target(target)
        if target_name is None:
            return False
        frame_id = self._frame_target_id(target_name)
        if frame_id is not None:
            return self._frame_handle(frame_id).visible
        return target_name in self._scene_frames

    def clearSceneFrames(self):
        for group_state in self._frame_groups.values():
            for handle in group_state.handles:
                handle.visible = False
        self._set_landmarks_visibility(False, frames=True)
        for state in self._scene_frames.values():
            self.viser_frames.pop(state.node_name, None)
            state.handle.remove()
        self._scene_frames.clear()
        if self._scene_frames_root is not None:
            self.viser_frames.pop(self._scene_frames_root_name, None)
            self._scene_frames_root.remove()
            self._scene_frames_root = None
        self._update_scene_frame_tree_toggles()
        self._update_selection_panel()

    def addLandmark(self, linkname, size=0.05):
        """Add a Gepetto-style landmark on a scene node."""
        if not self._viewer_initialized:
            if hasattr(self, "viewer") and self.viewer is not None:
                self.loadViewerModel()
            else:
                self.initViewer(loadModel=True)

        target_name = self._resolve_landmark_target(linkname)
        if target_name is None:
            return False

        self.deleteLandmark(target_name)

        frame_id = self._frame_target_id(target_name)
        geometry_state = self._geometry_overlay_state(target_name)
        needs_anchor = target_name not in self.viser_frames
        visible = self._landmark_initial_visibility(frame_id, geometry_state)

        anchor = None
        if needs_anchor:
            anchor = self.viewer.scene.add_frame(
                target_name,
                show_axes=False,
                visible=visible,
            )
            self.viser_frames[target_name] = anchor

        landmark_name = target_name + "/landmark"
        handle = self.viewer.scene.add_line_segments(
            landmark_name,
            points=_landmark_segments(size),
            colors=_LANDMARK_COLORS,
            line_width=2.0,
            visible=visible,
        )
        self.viser_frames[landmark_name] = handle

        state = _OverlayState(
            target_name=target_name,
            handle=handle,
            transform_handle=anchor,
            frame_id=frame_id,
            **(geometry_state or {}),
        )
        self._landmarks[target_name] = state
        self._update_overlays([state])
        self._update_selection_panel()
        return True

    def _landmark_initial_visibility(self, frame_id, geometry_state):
        if frame_id is not None:
            return self._frame_handle(frame_id).visible
        if geometry_state is None:
            return True
        if geometry_state["geometry_type"] == pin.GeometryType.VISUAL:
            return self._display.visuals
        if geometry_state["geometry_type"] == pin.GeometryType.COLLISION:
            return self._display.collisions
        return True

    def deleteLandmark(self, linkname):
        target_name = self._resolve_landmark_target(linkname)
        if target_name is None:
            target_name = str(linkname)
            target_exists = False
        else:
            target_exists = True

        state = self._landmarks.pop(target_name, None)
        if state is None:
            self._update_selection_panel()
            return target_exists

        landmark_name = state.target_name + "/landmark"
        self.viser_frames.pop(landmark_name, None)
        state.handle.remove()
        if state.transform_handle is not None:
            self.viser_frames.pop(state.target_name, None)
            state.transform_handle.remove()
        self._update_selection_panel()
        return True

    def removeLandmark(self, linkname):
        return self.deleteLandmark(linkname)

    def hasLandmark(self, linkname):
        target_name = self._resolve_landmark_target(linkname) or str(linkname)
        return target_name in self._landmarks

    def _set_landmarks_visibility(self, visibility, geometry_type=None, frames=False):
        for state in self._landmarks.values():
            if frames:
                if state.frame_id is None:
                    continue
            elif state.geometry_type != geometry_type:
                continue
            if state.transform_handle is not None:
                state.transform_handle.visible = visibility
            state.handle.visible = visibility

    def _overlay_transform(self, state):
        M = None
        if state.frame_id is not None:
            M = self.data.oMf[state.frame_id]
        elif state.geometry_type == pin.GeometryType.VISUAL:
            M = self.visual_data.oMg[state.geom_id]
        elif state.geometry_type == pin.GeometryType.COLLISION:
            M = self.collision_data.oMg[state.geom_id]
        elif state.contact_joint_name == "universe":
            return np.zeros(3), np.eye(3)
        elif state.contact_joint_name is not None:
            frame_id = self.model.getFrameId(state.contact_joint_name)
            if frame_id >= len(self.model.frames):
                return None
            M = self.data.oMf[frame_id]

        if M is None:
            return None
        return M.translation, M.rotation

    def _update_overlays(self, states):
        states = [state for state in states if state.transform_handle is not None]
        if not states:
            return

        if any(
            state.frame_id is not None or state.contact_joint_name is not None
            for state in states
        ):
            pin.updateFramePlacements(self.model, self.data)

        if (
            any(state.geometry_type == pin.GeometryType.VISUAL for state in states)
            and self.visual_model is not None
        ):
            pin.updateGeometryPlacements(
                self.model, self.data, self.visual_model, self.visual_data
            )

        if (
            any(state.geometry_type == pin.GeometryType.COLLISION for state in states)
            and self.collision_model is not None
        ):
            pin.updateGeometryPlacements(
                self.model, self.data, self.collision_model, self.collision_data
            )

        for state in states:
            if state.is_static and state.initialized:
                continue

            transform = self._overlay_transform(state)
            if transform is None:
                continue
            position, rotation = transform

            position_changed = state.last_position is None or not np.array_equal(
                position, state.last_position
            )
            rotation_changed = state.last_rotation is None or not np.array_equal(
                rotation, state.last_rotation
            )
            if not position_changed and not rotation_changed:
                continue
            if position_changed:
                state.transform_handle.position = position
                state.last_position = position.copy()
            if rotation_changed:
                state.transform_handle.wxyz = pin.Quaternion(rotation).coeffs()[
                    [3, 0, 1, 2]
                ]
                state.last_rotation = rotation.copy()
            state.initialized = True

    def _focus_scene_target(self, target, refresh=True):
        target_name = self._resolve_scene_frame_target(target)
        if target_name is None:
            return
        state = _OverlayState(
            target_name=target_name,
            handle=None,
            **self._overlay_state_kwargs(target_name),
        )

        if refresh:
            if state.frame_id is not None or state.contact_joint_name is not None:
                pin.updateFramePlacements(self.model, self.data)
            elif (
                state.geometry_type == pin.GeometryType.VISUAL
                and self.visual_model is not None
            ):
                pin.updateGeometryPlacements(
                    self.model, self.data, self.visual_model, self.visual_data
                )
            elif (
                state.geometry_type == pin.GeometryType.COLLISION
                and self.collision_model is not None
            ):
                pin.updateGeometryPlacements(
                    self.model, self.data, self.collision_model, self.collision_data
                )

        transform = self._overlay_transform(state)
        if transform is None:
            return
        position, _ = transform
        clients = self.viewer.get_clients()
        for client in clients.values():
            client.camera.look_at = position

    def _focus_selected(self):
        """Center the camera on the currently selected object."""
        self._focus_scene_target(self._selection.node_name)

    def _set_trajectory_status(self, text):
        if hasattr(self, "_trajectory_status_text"):
            self._trajectory_status_text.content = text

    def _load_visual_geometry_objects(self, visual_color):
        """Load visual objects, batching repeated simple primitives when possible."""
        batched_groups = {}
        fallback_objects = []
        for visual in self.visual_model.geometryObjects:
            batch_spec = self._make_visual_batch_spec(visual, visual_color)
            if batch_spec is None:
                fallback_objects.append(visual)
                continue

            (
                key,
                mesh_source,
                primitive_color,
                flat_shading,
                batch_kind,
                node_name,
                batch_parent_path,
                batch_parent_names,
                is_static,
            ) = batch_spec
            group = batched_groups.setdefault(
                key,
                {
                    "kind": batch_kind,
                    "mesh_source": mesh_source,
                    "color": primitive_color,
                    "flat_shading": flat_shading,
                    "parent_path": batch_parent_path,
                    "parent_names": batch_parent_names,
                    "is_static": is_static,
                    "objects": [],
                    "node_names": [],
                },
            )
            group["objects"].append(visual)
            group["node_names"].append(node_name)

        for index, group in enumerate(batched_groups.values()):
            objects = group["objects"]
            if len(objects) < 2:
                fallback_objects.extend(objects)
                continue
            if not self._load_batched_visual_geometry(index, group):
                fallback_objects.extend(objects)

        for visual in fallback_objects:
            self.loadViewerGeometryObject(visual, pin.GeometryType.VISUAL, visual_color)

    def _make_visual_batch_spec(self, geometry_object, color):
        """Return a batching key and mesh for simple visual primitives."""
        primitive_color, color_override, use_embedded_colors = (
            self._geometry_color_options(geometry_object, color)
        )
        primitive_color = tuple(float(value) for value in primitive_color)
        geom = geometry_object.geometry
        mesh_path = getattr(geometry_object, "meshPath", "")
        node_name = self.getGeometryObjectNodeName(
            geometry_object, pin.GeometryType.VISUAL, create_groups=False
        )
        batch_parent_path, batch_parent_names = self._get_visual_batch_parent(
            geometry_object
        )
        is_static = self._is_geometry_static(geometry_object)

        if (
            color_override is None
            and use_embedded_colors
            and len(mesh_path) > 0
            and (isinstance(geom, MESH_TYPES) or isinstance(geom, hppfcl.Convex))
        ):
            real_mesh_path = os.path.realpath(mesh_path)
            key = (batch_parent_path, is_static, "mesh_path", real_mesh_path)
            return (
                key,
                real_mesh_path,
                None,
                None,
                "trimesh",
                node_name,
                batch_parent_path,
                batch_parent_names,
                is_static,
            )

        if (
            color_override is not None
            and len(mesh_path) > 0
            and (isinstance(geom, MESH_TYPES) or isinstance(geom, hppfcl.Convex))
        ):
            real_mesh_path = os.path.realpath(mesh_path)
            key = (
                batch_parent_path,
                is_static,
                "colored_mesh_path",
                real_mesh_path,
                primitive_color,
            )
            return (
                key,
                real_mesh_path,
                primitive_color,
                False,
                "mesh_simple",
                node_name,
                batch_parent_path,
                batch_parent_names,
                is_static,
            )

        if isinstance(geom, hppfcl.Box):
            extents = tuple(float(value) for value in geom.halfSide * 2.0)
            mesh = trimesh.creation.box(extents=extents)
            primitive_key = ("box", extents)
            flat_shading = True
        elif isinstance(geom, hppfcl.Sphere):
            radius = float(geom.radius)
            mesh = trimesh.creation.icosphere(radius=radius)
            primitive_key = ("sphere", radius)
            flat_shading = False
        elif isinstance(geom, hppfcl.Cylinder):
            radius = float(geom.radius)
            height = float(geom.halfLength * 2.0)
            mesh = trimesh.creation.cylinder(radius=radius, height=height)
            primitive_key = ("cylinder", radius, height)
            flat_shading = False
        elif isinstance(geom, hppfcl.Capsule):
            radius = float(geom.radius)
            height = float(geom.halfLength * 2.0)
            mesh = trimesh.creation.capsule(radius=radius, height=height)
            primitive_key = ("capsule", radius, height)
            flat_shading = False
        elif isinstance(geom, hppfcl.Cone):
            radius = float(geom.radius)
            height = float(geom.halfLength * 2.0)
            mesh = trimesh.creation.cone(radius=radius, height=height)
            primitive_key = ("cone", radius, height)
            flat_shading = False
        else:
            return None

        key = (
            batch_parent_path,
            is_static,
            primitive_key,
            primitive_color,
            flat_shading,
        )
        return (
            key,
            mesh,
            primitive_color,
            flat_shading,
            "simple",
            node_name,
            batch_parent_path,
            batch_parent_names,
            is_static,
        )

    def _load_batched_visual_geometry(self, batch_index, group):
        objects = group["objects"]
        num_objects = len(objects)
        positions = np.zeros((num_objects, 3), dtype=np.float32)
        wxyzs = np.zeros((num_objects, 4), dtype=np.float32)
        wxyzs[:, 0] = 1.0
        mesh_scales = np.asarray(
            [geometry_object.meshScale for geometry_object in objects],
            dtype=np.float32,
        )

        self._create_hierarchy_nodes([*group["parent_names"], "visual_batch"])

        batch_name = (
            f"{group['parent_path']}/visual_batch_{group['kind']}_{batch_index}"
        )
        color = group["color"]
        if group["kind"] in ("simple", "mesh_simple"):
            mesh = group["mesh_source"]
            if group["kind"] == "mesh_simple":
                try:
                    mesh = self._load_simple_batch_mesh(mesh)
                except Exception as exc:
                    warnings.warn(
                        f"Failed to batch visual mesh {mesh}: {exc}",
                        UserWarning,
                        stacklevel=2,
                    )
                    return False
            handle = self.viewer.scene.add_batched_meshes_simple(
                batch_name,
                vertices=np.asarray(mesh.vertices, dtype=np.float32),
                faces=np.asarray(mesh.faces, dtype=np.uint32),
                batched_wxyzs=wxyzs,
                batched_positions=positions,
                batched_scales=mesh_scales,
                batched_colors=color[:3],
                opacity=color[3],
                flat_shading=group["flat_shading"],
                visible=self._display.visuals,
            )
        else:
            try:
                mesh = self._load_mesh(group["mesh_source"])
                handle = self.viewer.scene.add_batched_meshes_trimesh(
                    batch_name,
                    mesh=mesh,
                    batched_wxyzs=wxyzs,
                    batched_positions=positions,
                    batched_scales=mesh_scales,
                    visible=self._display.visuals,
                )
            except Exception as exc:
                warnings.warn(
                    f"Failed to batch visual mesh {group['mesh_source']}: {exc}",
                    UserWarning,
                    stacklevel=2,
                )
                return False
        self.viser_frames[batch_name] = handle
        self._visual_display_handles.append(handle)

        entries = []
        geom_ids = []
        for visual, node_name in zip(objects, group["node_names"]):
            geom_info = {
                "name": visual.name,
                "type": "visual",
                "geometry_type": pin.GeometryType.VISUAL,
            }
            geom_id = self.visual_model.getGeometryId(visual.name)
            self._node_to_geom_info[node_name] = geom_info
            entries.append(_BatchedGeometryEntry(node_name=node_name))
            geom_ids.append(geom_id)

        batch = _BatchedGeometryState(
            handle=handle,
            entries=entries,
            geom_ids=geom_ids,
            positions=positions,
            wxyzs=wxyzs,
            is_static=group["is_static"],
        )
        self._visual_batched_geometry_frames.append(batch)
        self._register_mesh_click(
            handle,
            len(mesh.faces),
            lambda: self._register_batched_geometry_click_callback(batch),
        )
        return True

    def _load_simple_batch_mesh(self, mesh_path):
        mesh = self._load_mesh(mesh_path)
        if isinstance(mesh, trimesh.Scene):
            mesh = mesh.dump(concatenate=True)
        if not hasattr(mesh, "vertices") or not hasattr(mesh, "faces"):
            msg = f"mesh does not expose vertices/faces: {type(mesh)}"
            raise ValueError(msg)
        return mesh

    def _geometry_color_options(self, geometry_object, color):
        if color is not None:
            color_override = color
            use_embedded_colors = False
        elif geometry_object.overrideMaterial:
            color_override = geometry_object.meshColor
            use_embedded_colors = False
        else:
            color_override = None
            use_embedded_colors = True

        primitive_color = (
            (0.5, 0.5, 0.5, 1.0) if use_embedded_colors else color_override
        )
        return primitive_color, color_override, use_embedded_colors

    def loadViewerGeometryObject(self, geometry_object, geometry_type, color=None):
        """Load a single geometry object with hierarchical naming."""
        node_name = self.getGeometryObjectNodeName(
            geometry_object, geometry_type, create_groups=True
        )

        geom = geometry_object.geometry

        primitive_color, color_override, use_embedded_colors = (
            self._geometry_color_options(geometry_object, color)
        )
        mesh_scale = tuple(float(value) for value in geometry_object.meshScale)

        type_str = (
            "collision" if geometry_type == pin.GeometryType.COLLISION else "visual"
        )

        try:
            triangles = 0
            if isinstance(geom, hppfcl.Box):
                frame = self.viewer.scene.add_box(
                    node_name,
                    dimensions=geom.halfSide * 2.0,
                    color=primitive_color[:3],
                    opacity=primitive_color[3],
                    scale=mesh_scale,
                )
            elif isinstance(geom, hppfcl.Sphere):
                frame = self.viewer.scene.add_icosphere(
                    node_name,
                    radius=geom.radius,
                    color=primitive_color[:3],
                    opacity=primitive_color[3],
                    scale=mesh_scale,
                )
            elif isinstance(geom, hppfcl.Cylinder):
                mesh = trimesh.creation.cylinder(
                    radius=geom.radius,
                    height=geom.halfLength * 2.0,
                )
                frame = self.viewer.scene.add_mesh_simple(
                    node_name,
                    mesh.vertices,
                    mesh.faces,
                    color=primitive_color[:3],
                    opacity=primitive_color[3],
                    scale=mesh_scale,
                )
            elif isinstance(geom, hppfcl.Capsule):
                mesh = trimesh.creation.capsule(
                    radius=geom.radius,
                    height=geom.halfLength * 2.0,
                )
                frame = self.viewer.scene.add_mesh_simple(
                    node_name,
                    mesh.vertices,
                    mesh.faces,
                    color=primitive_color[:3],
                    opacity=primitive_color[3],
                    scale=mesh_scale,
                )
            elif isinstance(geom, hppfcl.Cone):
                mesh = trimesh.creation.cone(
                    radius=geom.radius,
                    height=geom.halfLength * 2.0,
                )
                frame = self.viewer.scene.add_mesh_simple(
                    node_name,
                    mesh.vertices,
                    mesh.faces,
                    color=primitive_color[:3],
                    opacity=primitive_color[3],
                    scale=mesh_scale,
                )
            elif isinstance(geom, MESH_TYPES):
                frame, triangles = self._add_mesh_from_path(
                    node_name,
                    geometry_object.meshPath,
                    color_override,
                    use_embedded_colors,
                    scale=mesh_scale,
                )
            elif isinstance(geom, hppfcl.Convex):
                if len(geometry_object.meshPath) > 0:
                    frame, triangles = self._add_mesh_from_path(
                        node_name,
                        geometry_object.meshPath,
                        color_override,
                        use_embedded_colors,
                        scale=mesh_scale,
                    )
                else:
                    frame = self._add_mesh_from_convex(
                        node_name,
                        geom,
                        color_override or (0.5, 0.5, 0.5, 1.0),
                        mesh_scale,
                    )
            else:
                msg = f"Unsupported geometry type for {geometry_object.name} ({type(geom)})"
                warnings.warn(msg, category=UserWarning, stacklevel=2)
                return

            # Store geometry info for selection lookups
            geom_info = {
                "name": geometry_object.name,
                "type": type_str,
                "geometry_type": geometry_type,
            }

            frames = [frame]
            self.viser_frames[node_name] = frame
            self._node_to_geom_info[node_name] = geom_info
            self._register_mesh_click(
                frame,
                triangles,
                lambda: self._register_click_callback(frame, node_name),
            )

            geom_model = (
                self.collision_model
                if geometry_type == pin.GeometryType.COLLISION
                else self.visual_model
            )
            if geom_model is not None:
                geom_id = geom_model.getGeometryId(geometry_object.name)
                cached_entry = _GeometryFrameState(
                    geom_id,
                    tuple(frames),
                    is_static=self._is_geometry_static(geometry_object),
                )
                if geometry_type == pin.GeometryType.COLLISION:
                    self._collision_geometry_frames.append(cached_entry)
                else:
                    self._visual_geometry_frames.append(cached_entry)
                    self._visual_display_handles.extend(frames)
            if self._scene_frame_tree_root is not None:
                self._rebuild_scene_frame_tree()

        except Exception as e:
            msg = (
                "Error while loading geometry object: "
                f"{geometry_object.name}\nError message:\n{e}"
            )
            warnings.warn(msg, category=UserWarning, stacklevel=2)

    def _add_mesh_from_path(
        self, name, mesh_path, color, use_embedded_colors, scale=1.0
    ):
        """Load a mesh from a file, return its handle and triangle count."""
        mesh = self._load_mesh(mesh_path)
        handle = self._load_standard_mesh(
            name, mesh, color, use_embedded_colors, scale=scale
        )
        return handle, len(mesh.faces)

    def _load_mesh(self, mesh_path):
        try:
            return trimesh.load_mesh(mesh_path)
        except ImportError as exc:
            if os.path.splitext(mesh_path)[1].lower() == ".dae":
                msg = (
                    f"Failed to load COLLADA mesh {mesh_path}. "
                    "Install pycollada so trimesh can read .dae files."
                )
                raise ImportError(msg) from exc
            raise

    def _load_standard_mesh(self, name, mesh, color, use_embedded_colors, scale=1.0):
        """Add a trimesh mesh, preserving embedded colors when requested."""
        # if we should use embedded colors and no explicit override, use trimesh mesh
        if use_embedded_colors and color is None:
            return self.viewer.scene.add_mesh_trimesh(name, mesh, scale=scale)

        # If explicit color provided use it as override
        if color is not None:
            return self.viewer.scene.add_mesh_simple(
                name,
                mesh.vertices,
                mesh.faces,
                color=color[:3],
                opacity=color[3],
                scale=scale,
            )

        return self.viewer.scene.add_mesh_trimesh(name, mesh, scale=scale)

    def _add_mesh_from_convex(self, name, geom, color, scale=1.0):
        """Load a mesh from triangles stored inside a hppfcl.Convex."""
        num_tris = geom.num_polygons
        call_triangles = geom.polygons
        call_vertices = geom.points

        vertices = call_vertices()
        vertices = vertices.astype(np.float32)
        faces = np.empty((num_tris, 3), dtype=int)
        for k in range(num_tris):
            tri = call_triangles(k)
            faces[k] = [tri[i] for i in range(3)]

        return self.viewer.scene.add_mesh_simple(
            name,
            vertices,
            faces,
            color=color[:3],
            opacity=color[3],
            scale=scale,
        )

    def enableProfiling(self, print_every=120, reset=True, reset_after_print=False):
        """Enable lightweight playback/display timing diagnostics.

        Args:
            print_every: Print stats every N animation frames. Use 0 to disable
                automatic printing and call printProfilingStats() manually.
            reset: Clear previous accumulated stats.
            reset_after_print: Clear stats after each automatic print.
        """
        if reset:
            self.resetProfilingStats()
        self._profiler.enabled = True
        self._profiler.print_every = int(print_every)
        self._profiler.reset_after_print = reset_after_print

    def disableProfiling(self):
        """Disable playback/display timing diagnostics."""
        self._profiler.enabled = False

    def resetProfilingStats(self):
        """Clear accumulated profiling stats."""
        self._profiler.entries.clear()
        self._profiler.animation_frames = 0

    def profilingStats(self):
        """Return profiling stats as a nested dictionary."""
        stats = {}
        for name, entry in self._profiler.entries.items():
            total = entry.total * 1000.0 if entry.unit == "ms" else entry.total
            max_value = entry.max * 1000.0 if entry.unit == "ms" else entry.max
            stats[name] = {
                "count": entry.count,
                "total": total,
                "average": total / entry.count if entry.count else 0.0,
                "max": max_value,
                "unit": entry.unit,
            }
        return stats

    def printProfilingStats(self, reset=False, limit=40):
        """Print accumulated profiling stats sorted by total cost."""
        print(self._formatProfilingStats(limit=limit))
        if reset:
            self.resetProfilingStats()

    def _formatProfilingStats(self, limit=40):
        entries = list(self._profiler.entries.items())
        if not entries:
            return "[pyhpp_viser profiler] no samples"

        def sort_key(item):
            name, entry = item
            return (entry.unit != "ms", -entry.total, name)

        lines = ["[pyhpp_viser profiler]"]
        lines.append(
            "name                                      count      total        avg        max"
        )
        lines.append("-" * 84)
        for name, entry in sorted(entries, key=sort_key)[:limit]:
            scale = 1000.0 if entry.unit == "ms" else 1.0
            total = entry.total * scale
            avg = total / entry.count if entry.count else 0.0
            max_value = entry.max * scale
            unit = "ms" if entry.unit == "ms" else entry.unit
            lines.append(
                f"{name:<40} {entry.count:>6} {total:>10.3f} "
                f"{avg:>10.3f} {max_value:>10.3f} {unit}"
            )
        return "\n".join(lines)

    def _profile_start(self):
        return time.perf_counter() if self._profiler.enabled else None

    def _profile_since(self, name, start):
        if start is not None:
            self._profile_value(name, time.perf_counter() - start, "ms")

    def _profile_value(self, name, value, unit="ms"):
        if not self._profiler.enabled:
            return
        entry = self._profiler.entries.get(name)
        if entry is None:
            entry = _ProfilerEntry(unit=unit)
            self._profiler.entries[name] = entry
        entry.total += value
        entry.count += 1
        entry.max = max(entry.max, value)

    def _profile_message_counter(self):
        if not self._profiler.enabled or not hasattr(self, "viewer"):
            return None
        try:
            return self.viewer._websock_server._broadcast_buffer.message_counter
        except AttributeError:
            return None

    def _profile_messages_since(self, name, start):
        if start is None:
            return
        end = self._profile_message_counter()
        if end is not None:
            self._profile_value(name, float(end - start), "messages")

    def _profile_animation_frame(self):
        if not self._profiler.enabled:
            return
        self._profiler.animation_frames += 1
        print_every = self._profiler.print_every
        if print_every > 0 and self._profiler.animation_frames % print_every == 0:
            self.printProfilingStats(reset=self._profiler.reset_after_print)

    def setPlaybackUpdateRates(
        self,
        visuals=None,
        collisions=None,
        frames=None,
        contact_surfaces=None,
    ):
        """Set display update caps used only during path playback.

        A value of 0 disables the cap for that display component.
        """
        updates = {
            "visuals": visuals,
            "collisions": collisions,
            "frames": frames,
            "contact_surfaces": contact_surfaces,
        }
        for component, value in updates.items():
            if value is None:
                continue
            setattr(self._playback_update_rates, f"{component}_fps", float(value))
            self._reset_playback_update_timer(component)

    def _reset_playback_update_timer(self, component=None):
        if component is None:
            self._playback_update_rates.last_updates.clear()
        else:
            self._playback_update_rates.last_updates.pop(component, None)

    def _should_update_display_component(self, component, now):
        if not self._path_player.playing:
            return True

        fps = getattr(self._playback_update_rates, f"{component}_fps")
        if fps <= 0:
            return True

        last_update = self._playback_update_rates.last_updates.get(component)
        if last_update is None or now - last_update >= 1.0 / fps:
            self._playback_update_rates.last_updates[component] = now
            return True

        self._profile_value(f"display.{component}_throttled", 1.0, "frames")
        return False

    def display(self, q=None):
        """Display the robot at configuration q."""
        display_start = self._profile_start()
        messages_start = self._profile_message_counter()

        if q is not None:
            self._displayed_config = np.asarray(q).copy()
            fk_start = self._profile_start()
            pin.forwardKinematics(self.model, self.data, q)
            self._profile_since("display.forward_kinematics", fk_start)

        update_time = time.perf_counter()
        atomic_start = self._profile_start()
        with self.viewer.atomic():
            if (
                self._display.visuals
                and self.visual_model is not None
                and self._should_update_display_component("visuals", update_time)
            ):
                visuals_start = self._profile_start()
                self._update_geometry_frames(
                    self.visual_model,
                    self.visual_data,
                    self._visual_geometry_frames,
                    "visuals",
                    self._visual_batched_geometry_frames,
                )
                self._profile_since("display.visuals", visuals_start)

            if (
                self._display.collisions
                and self.collision_model is not None
                and self._should_update_display_component("collisions", update_time)
            ):
                collisions_start = self._profile_start()
                self._update_geometry_frames(
                    self.collision_model,
                    self.collision_data,
                    self._collision_geometry_frames,
                    "collisions",
                )
                self._profile_since("display.collisions", collisions_start)

            if self._should_update_display_component("frames", update_time):
                frames_start = self._profile_start()
                self.updateFrames()
                self._update_overlays(self._scene_frames.values())
                self._profile_since("display.frames", frames_start)
            if self._display.contact_surfaces and self._should_update_display_component(
                "contact_surfaces", update_time
            ):
                contacts_start = self._profile_start()
                self.updateContactSurfaces()
                self._profile_since("display.contact_surfaces", contacts_start)
            overlays_start = self._profile_start()
            self._update_overlays(self._landmarks.values())
            self._profile_since("display.overlays", overlays_start)
        self._profile_since("display.atomic_block", atomic_start)
        self._profile_messages_since("display.queued_messages", messages_start)
        self._profile_since("display.total", display_start)

    def _update_geometry_frames(
        self,
        geom_model,
        geom_data,
        geometry_frames,
        label,
        batched_geometry_frames=None,
    ):
        total_start = self._profile_start()
        pin_start = self._profile_start()
        pin.updateGeometryPlacements(self.model, self.data, geom_model, geom_data)
        self._profile_since(f"{label}.update_geometry_placements", pin_start)

        queue_start = self._profile_start()
        changed_entries = 0
        skipped_entries = 0
        for entry in geometry_frames:
            if entry.is_static and entry.initialized:
                skipped_entries += 1
                continue

            M = geom_data.oMg[entry.geom_id]
            position = M.translation
            rotation = M.rotation

            position_changed = entry.last_position is None or not np.array_equal(
                position, entry.last_position
            )
            rotation_changed = entry.last_rotation is None or not np.array_equal(
                rotation, entry.last_rotation
            )
            if not position_changed and not rotation_changed:
                skipped_entries += 1
                continue

            changed_entries += 1
            wxyz = None
            if rotation_changed:
                wxyz = pin.Quaternion(rotation).coeffs()[[3, 0, 1, 2]]

            for frame in entry.frames:
                if position_changed:
                    frame.position = position
                if rotation_changed:
                    frame.wxyz = wxyz

            if position_changed:
                entry.last_position = position.copy()
            if rotation_changed:
                entry.last_rotation = rotation.copy()
            entry.initialized = True
        self._profile_value(
            f"{label}.changed_geometry_entries", float(changed_entries), "entries"
        )
        self._profile_value(
            f"{label}.skipped_geometry_entries", float(skipped_entries), "entries"
        )
        self._profile_since(f"{label}.queue_transforms", queue_start)
        if batched_geometry_frames:
            self._update_batched_geometry_frames(
                geom_data, batched_geometry_frames, label
            )
        self._profile_since(f"{label}.total", total_start)

    def _update_batched_geometry_frames(
        self, geom_data, batched_geometry_frames, label
    ):
        total_entries = 0
        queued_batches = 0
        skipped_batches = 0
        fill_start = self._profile_start()
        for batch in batched_geometry_frames:
            total_entries += len(batch.entries)
            if batch.is_static and batch.initialized:
                skipped_batches += 1
                continue

            for index, geom_id in enumerate(batch.geom_ids):
                M = geom_data.oMg[geom_id]
                batch.positions[index] = M.translation
                batch.wxyzs[index] = pin.Quaternion(M.rotation).coeffs()[[3, 0, 1, 2]]
        self._profile_since(f"{label}.batched_geometry.fill_arrays", fill_start)

        queue_start = self._profile_start()
        for batch in batched_geometry_frames:
            if batch.is_static and batch.initialized:
                continue

            queued_batches += 1
            batch.handle.batched_positions = batch.positions.copy()
            batch.handle.batched_wxyzs = batch.wxyzs.copy()
            batch.initialized = True

        self._profile_value(
            f"{label}.queued_batched_geometry", float(queued_batches), "batches"
        )
        self._profile_value(
            f"{label}.skipped_batched_geometry", float(skipped_batches), "batches"
        )
        self._profile_value(
            f"{label}.batched_geometry_entries", float(total_entries), "entries"
        )
        self._profile_since(f"{label}.queue_batched_transforms", queue_start)

    def updateFrames(self):
        """Update the position and orientation of visible frames."""
        total_start = self._profile_start()
        pin_start = self._profile_start()
        pin.updateFramePlacements(self.model, self.data)
        self._profile_since("frames.update_frame_placements", pin_start)

        for group_state in self._frame_groups.values():
            fill_start = self._profile_start()
            for handle, frame_id in zip(group_state.handles, group_state.frame_ids):
                if not handle.visible:
                    continue
                M = self.data.oMf[frame_id]
                handle.position = M.translation
                handle.wxyz = pin.Quaternion(M.rotation).coeffs()[[3, 0, 1, 2]]
            self._profile_since(
                f"frames.{group_state.group}.queue_transforms", fill_start
            )
        self._profile_since("frames.total", total_start)

    def displayCollisions(self, visibility):
        """Set whether to display collision objects or not."""
        self._display.collisions = visibility
        if visibility:
            self._reset_playback_update_timer("collisions")
        if self.collision_model is None:
            return

        for state in self._collision_geometry_frames:
            for frame in state.frames:
                frame.visible = visibility
        self._set_landmarks_visibility(
            visibility, geometry_type=pin.GeometryType.COLLISION
        )

    def displayVisuals(self, visibility):
        """Set whether to display visual objects or not."""
        self._display.visuals = visibility
        if visibility:
            self._reset_playback_update_timer("visuals")
        for frame in self._visual_display_handles:
            frame.visible = visibility
        self._set_landmarks_visibility(
            visibility, geometry_type=pin.GeometryType.VISUAL
        )

    def displayShadows(self, visibility):
        """Set whether the default lights cast shadows or not."""
        self._display.shadows = visibility
        self.viewer.scene.configure_default_lights(cast_shadow=visibility)

    def setLargeMeshesClickable(self, clickable):
        """Set whether meshes over CLICKABLE_TRIANGLE_LIMIT triangles can be clicked.

        The browser tests every triangle of clickable meshes on each pointer
        move, which slows camera moves on large meshes.
        """
        if clickable == self._display.large_mesh_clicks:
            return
        self._display.large_mesh_clicks = clickable
        for handle, register in self._large_meshes:
            if clickable:
                register()
            else:
                handle.remove_click_callback("all")

    def displayFrames(self, visibility):
        """Set whether to display all model frames."""
        if visibility:
            self._reset_playback_update_timer("frames")
        for group_state in self._frame_groups.values():
            for handle in group_state.handles:
                handle.visible = visibility
        if visibility:
            self.updateFrames()
        self._set_landmarks_visibility(visibility, frames=True)
        self._update_scene_frame_tree_toggles()
        self._update_selection_panel()

    def loadContactSurfaces(self, robot, color=(0.2, 0.8, 0.2, 0.5)):
        """Load contact surfaces from a manipulation device.

        Args:
            robot: A pyhpp.manipulation.Device with contact surfaces
            color: RGBA tuple for surface color (default: semi-transparent green)
        """
        if not hasattr(robot, "contactSurfaces"):
            warnings.warn(
                "Robot does not have contactSurfaces method. ",
                UserWarning,
            )
            return

        surfaces = robot.contactSurfaces()
        if not surfaces:
            return

        contact_root = self.viewerRootNodeName + "/contact_surfaces"
        self._contact_surfaces_root = self.viewer.scene.add_frame(
            contact_root, show_axes=False, visible=False
        )

        for surface_name, surface_list in surfaces.items():
            for idx, surface_data in enumerate(surface_list):
                joint_name = surface_data["joint"]
                points = surface_data["points"]

                if len(points) < 3:
                    continue

                node_name = f"{contact_root}/{surface_name}_{idx}"
                vertices = np.array(points, dtype=np.float32)
                num_pts = len(vertices)

                if num_pts == 3:
                    faces = np.array([[0, 1, 2]], dtype=np.int32)
                else:
                    faces = self._triangulate_convex_polygon(num_pts)

                try:
                    mesh_handle = self.viewer.scene.add_mesh_simple(
                        node_name,
                        vertices,
                        faces,
                        color=color[:3],
                        opacity=color[3],
                        side="double",
                    )
                    self._contact_surface_frames[node_name] = mesh_handle
                    self._contact_surface_joints[node_name] = joint_name
                    self.viser_frames[node_name] = mesh_handle
                    self._node_to_geom_info[node_name] = {
                        "name": f"{surface_name}_{idx}",
                        "type": "contact_surface",
                    }
                    self._register_click_callback(mesh_handle, node_name)
                except Exception as e:
                    warnings.warn(
                        f"Failed to create contact surface {surface_name}: {e}",
                        UserWarning,
                    )
        if self._scene_frame_tree_root is not None:
            self._rebuild_scene_frame_tree()

    def _triangulate_convex_polygon(self, num_vertices):
        """Triangulate a convex polygon using fan triangulation."""
        faces = []
        for i in range(1, num_vertices - 1):
            faces.append([0, i, i + 1])
        return np.array(faces, dtype=np.int32)

    def displayContactSurfaces(self, visibility):
        """Set whether to display contact surfaces or not."""
        self._display.contact_surfaces = visibility
        if visibility:
            self._reset_playback_update_timer("contact_surfaces")
        if self._contact_surfaces_root is not None:
            self._contact_surfaces_root.visible = visibility
        if visibility:
            self.updateContactSurfaces()

    def updateContactSurfaces(self):
        """Update contact surface positions based on current joint transforms."""
        total_start = self._profile_start()
        for node_name, mesh_handle in self._contact_surface_frames.items():
            joint_name = self._contact_surface_joints[node_name]
            if joint_name == "universe":
                continue

            frame_id = self.model.getFrameId(joint_name)
            if frame_id >= len(self.model.frames):
                continue
            M = self.data.oMf[frame_id]
            queue_start = self._profile_start()
            mesh_handle.position = M.translation
            mesh_handle.wxyz = pin.Quaternion(M.rotation).coeffs()[[3, 0, 1, 2]]
            self._profile_since("contacts.queue_transforms", queue_start)
        self._profile_since("contacts.total", total_start)

    def captureImage(self, w=None, h=None, client_id=None, transport_format="jpeg"):
        """Capture an image from the Viser viewer."""
        clients = self.viewer.get_clients()
        if len(clients) == 0:
            raise RuntimeError("Viser server has no attached clients!")

        if client_id is None:
            cli = next(iter(clients.values()))
        elif client_id not in clients:
            raise RuntimeError(
                f"Viser server does not have a client with ID '{client_id}'"
            )
        else:
            cli = clients[client_id]

        height = h or cli.camera.image_height
        width = w or cli.camera.image_width
        return cli.get_render(
            height=height, width=width, transport_format=transport_format
        )

    def loadPath(self, path, name=None):
        """Load and select a path. Return its name for plotting trajectories."""
        if not self._viewer_initialized:
            if hasattr(self, "viewer") and self.viewer is not None:
                self.loadViewerModel()
            else:
                self.initViewer(loadModel=True)

        if name is None:
            name = f"Path {self._path_player.counter}"
            while name in self._path_player.paths:
                self._path_player.counter += 1
                name = f"Path {self._path_player.counter}"
            self._path_player.counter += 1

        if name in self._path_player.paths:
            for trace_name, trace in list(self._path_trajectories.items()):
                if trace.path_name == name:
                    self.removeTrajectory(trace_name)
        self._path_player.paths[name] = path
        options = list(self._path_player.paths)
        self.path_dropdown.options = options
        self.trajectory_path_dropdown.options = options
        self.trajectory_path_dropdown.value = name
        self._select_path(name)
        return name

    def _select_path(self, name):
        """Stop playback before changing its path and resetting the slider."""
        self._path_player.playing = False
        thread = self._path_player.thread
        if thread is not None and thread.is_alive():
            thread.join()
        path = self._path_player.paths[name]
        self._path_player.current = path
        self.path_dropdown.value = name
        self._path_player.update_lock = True
        self.path_slider.value = 0.0
        self.path_slider.max = float(path.length())
        self._path_player.update_lock = False
        q, success = path.eval(0.0)
        if success:
            self.display(q)

    def _trajectory_root_name(self):
        root = self.viewerRootNodeName + "/trajectories"
        if root not in self.viser_frames:
            self.viser_frames[root] = self.viewer.scene.add_frame(root, show_axes=False)
        return root

    def _frame_id_from_target(self, frame):
        if isinstance(frame, str):
            frame_id = self.model.getFrameId(frame)
        else:
            frame_id = int(frame)
        if frame_id < 0 or frame_id >= len(self.model.frames):
            return None
        return frame_id

    def _sample_frame_trajectory(self, path, frame_id, samples):
        samples = max(2, int(samples))
        path_length = float(path.length())
        data = self.model.createData()
        positions = []
        for t in np.linspace(0.0, path_length, samples):
            q, success = path.eval(float(t))
            if not success:
                return None
            pin.forwardKinematics(self.model, data, q)
            pin.updateFramePlacements(self.model, data)
            positions.append(data.oMf[frame_id].translation.copy())
        return np.asarray(positions, dtype=np.float32)

    def plotFrameTrajectory(
        self,
        frame,
        path=None,
        samples=200,
        color=None,
        line_width=3.0,
        name=None,
    ):
        """Plot a frame along a path object, loaded path name, or current path.

        Colors cycle automatically; explicit RGB accepts 0-255 or 0-1 values.
        Replotting the same path/frame replaces its trace and keeps its color.
        Use distinct scene names to draw multiple traces of the same path/frame.
        """
        if not self._viewer_initialized:
            if hasattr(self, "viewer") and self.viewer is not None:
                self.loadViewerModel()
            else:
                self.initViewer(loadModel=True)

        path_name = path if isinstance(path, str) else None
        if path is None:
            path = self._path_player.current
        elif isinstance(path, str):
            path = self._path_player.paths[path]
        if path is None:
            self._set_trajectory_status("Trajectory: no path selected")
            return False

        frame_id = self._frame_id_from_target(frame)
        if frame_id is None:
            self._set_trajectory_status("Trajectory: unknown frame")
            return False

        positions = self._sample_frame_trajectory(path, frame_id, samples)
        if positions is None:
            self._set_trajectory_status("Trajectory: path evaluation failed")
            return False

        if path_name is None:
            path_name = next(
                (
                    key
                    for key, value in self._path_player.paths.items()
                    if value is path
                ),
                None,
            )
        if path_name is None:
            path_name = self.loadPath(path)
        segments = np.stack([positions[:-1], positions[1:]], axis=1)
        target_name = self.model.frames[frame_id].name
        trace_name = name
        if trace_name is None:
            root = self._trajectory_root_name()
            trace_name = f"{root}/{quote(path_name, safe='')}/frame_{frame_id}"

        previous = self._path_trajectories.get(trace_name)
        if color is None:
            used_colors = {
                tuple(t.handle.colors) for t in self._path_trajectories.values()
            }
            color = (
                previous.handle.colors
                if previous is not None
                else next(
                    (c for c in _TRAJECTORY_COLORS if c not in used_colors),
                    _TRAJECTORY_COLORS[
                        len(self._path_trajectories) % len(_TRAJECTORY_COLORS)
                    ],
                )
            )
        else:
            color = np.asarray(color[:3], dtype=float)
            if np.max(color) <= 1.0:
                color *= 255.0
        if previous is not None:
            self.removeTrajectory(trace_name)
        handle = self.viewer.scene.add_line_segments(
            trace_name,
            points=segments,
            colors=np.clip(color, 0.0, 255.0).astype(np.uint8),
            line_width=float(line_width),
        )
        title = f"{path_name} — {target_name} [{frame_id}]"
        label = self.viewer.scene.add_label(
            trace_name + "/label",
            title,
            position=positions[len(positions) // 2],
            visible=False,
        )
        trace = _TrajectoryState(path_name, handle, label)
        self._path_trajectories[trace_name] = trace
        self._create_trajectory_entry(trace_name, trace, title)
        self._set_trajectory_status(f"Trajectory: {title}")
        return True

    def plotFrameTrajectories(self, frame, paths=None, samples=200, line_width=3.0):
        """Plot a frame for all loaded paths, or an iterable of paths/names."""
        if paths is None:
            paths = list(self._path_player.paths)
        results = [
            self.plotFrameTrajectory(
                frame, path=path, samples=samples, line_width=line_width
            )
            for path in paths
        ]
        return bool(results) and all(results)

    def _create_trajectory_entry(self, name, trace, title):
        with self._trajectory_list_folder:
            trace.folder = self.viewer.gui.add_folder(title, expand_by_default=False)
        with trace.folder:
            visible = self.viewer.gui.add_checkbox("Visible", initial_value=True)
            label = self.viewer.gui.add_checkbox("Show Label", initial_value=False)
            color = self.viewer.gui.add_rgb(
                "Color",
                initial_value=tuple(int(c) for c in trace.handle.colors),
                hint=title,
            )
            width = self.viewer.gui.add_slider(
                "Line Width",
                min=1,
                max=max(10, trace.handle.line_width),
                step=0.5,
                initial_value=trace.handle.line_width,
            )
            follow = self.viewer.gui.add_button(
                "Select in Player", hint=f"Follow path: {trace.path_name}"
            )
            remove = self.viewer.gui.add_button("Remove")

        @visible.on_update
        def _on_visible(_):
            trace.handle.visible = visible.value
            trace.label.visible = visible.value and label.value

        @label.on_update
        def _on_label(_):
            trace.label.visible = visible.value and label.value

        @color.on_update
        def _on_color(_):
            trace.handle.colors = np.asarray(color.value, dtype=np.uint8)

        @width.on_update
        def _on_width(_):
            trace.handle.line_width = width.value

        @follow.on_click
        def _on_follow(_):
            self._select_path(trace.path_name)
            self.trajectory_path_dropdown.value = trace.path_name
            self._set_trajectory_status(f"Player: {trace.path_name}")

        @remove.on_click
        def _on_remove(_):
            self.removeTrajectory(name)

    def plotSelectedTrajectory(
        self,
        samples=200,
        color=None,
        line_width=3.0,
        path=None,
    ):
        """Plot the current selection trajectory over the current path."""
        if self._selection.frame_id is None:
            self._set_trajectory_status("Trajectory: select a frame")
            return False
        return self.plotFrameTrajectory(
            self._selection.frame_id,
            path=path,
            samples=samples,
            color=color,
            line_width=line_width,
        )

    def removeTrajectory(self, name):
        """Remove a trajectory by its scene name, including its controls."""
        trace = self._path_trajectories.pop(name)
        trace.label.remove()
        trace.handle.remove()
        trace.folder.remove()

    def clearTrajectories(self):
        """Remove all plotted path trajectories."""
        for name in list(self._path_trajectories):
            self.removeTrajectory(name)
        self._set_trajectory_status("")

    def _start_path_animation(self):
        """Start animating the path in a background thread."""
        if self._path_player.current is None:
            return
        if self._path_player.thread is not None and self._path_player.thread.is_alive():
            return

        def animate():
            self._reset_playback_update_timer()
            length_start = self._profile_start()
            path_length = self._path_player.current.length()
            self._profile_since("animation.path_length", length_start)
            path_time = self.path_slider.value
            last_wall_time = time.perf_counter()
            slider_update_counter = 0

            while self._path_player.playing and path_time < path_length:
                frame_start = time.perf_counter()
                target_frame_time = 1.0 / self.fps_slider.value

                wall_dt = frame_start - last_wall_time
                last_wall_time = frame_start

                path_time += wall_dt * self.speed_slider.value
                path_time = min(path_time, path_length)

                eval_start = self._profile_start()
                q, success = self._path_player.current.eval(path_time)
                self._profile_since("animation.path_eval", eval_start)

                if success:
                    display_start = self._profile_start()
                    self.display(q)
                    self._profile_since("animation.display", display_start)

                slider_update_counter += 1
                if slider_update_counter >= 10:
                    slider_start = self._profile_start()
                    self._path_player.update_lock = True
                    self.path_slider.value = path_time
                    self._path_player.update_lock = False
                    slider_update_counter = 0
                    self._profile_since("animation.slider_update", slider_start)

                # Adaptive sleep
                elapsed = time.perf_counter() - frame_start
                self._profile_value("animation.frame_work", elapsed, "ms")
                sleep_time = max(0, target_frame_time - elapsed)
                if sleep_time > 0:
                    sleep_start = self._profile_start()
                    time.sleep(sleep_time)
                    self._profile_since("animation.sleep", sleep_start)
                else:
                    self._profile_value("animation.over_budget_frames", 1.0, "frames")
                    time.sleep(0)
                self._profile_animation_frame()

            self._path_player.update_lock = True
            self.path_slider.value = 0.0 if path_time >= path_length else path_time
            self._path_player.update_lock = False

            self._path_player.playing = False

        self._path_player.thread = threading.Thread(target=animate, daemon=True)
        self._path_player.thread.start()

    def _create_graph_viewer_controls(self):
        """Create GUI controls for constraint graph viewer integration."""
        self._graph_button = self.viewer.gui.add_button("Show Graph Viewer")

        @self._graph_button.on_click
        def _on_show_graph_click(_):
            self._launch_graph_viewer()
            if not self.start_qt_viewer:
                import webbrowser

                webbrowser.open(
                    f"http://{self._react_graph_viewer_host}:{self._react_graph_viewer_port}"
                )

    def _create_visibility_toggles(self):
        """Create checkboxes for toggling visibility of scene elements."""
        vis_checkbox = self.viewer.gui.add_checkbox(
            "Show Visuals", initial_value=self._display.visuals
        )
        col_checkbox = self.viewer.gui.add_checkbox(
            "Show Collisions", initial_value=self._display.collisions
        )
        contacts_checkbox = self.viewer.gui.add_checkbox(
            "Show Contact Surfaces", initial_value=False
        )
        shadows_checkbox = self.viewer.gui.add_checkbox(
            "Show Shadows", initial_value=self._display.shadows
        )
        large_meshes_checkbox = self.viewer.gui.add_checkbox(
            "Select Large Meshes",
            initial_value=self._display.large_mesh_clicks,
            hint=f"Meshes over {CLICKABLE_TRIANGLE_LIMIT} triangles; slows camera moves",
        )
        rates_folder = self.viewer.gui.add_folder("Playback Update Rates")
        with rates_folder:
            visual_rate_slider = self.viewer.gui.add_slider(
                "Visual FPS",
                min=0,
                max=120,
                step=5,
                initial_value=self._playback_update_rates.visuals_fps,
            )
            collision_rate_slider = self.viewer.gui.add_slider(
                "Collision FPS",
                min=0,
                max=120,
                step=5,
                initial_value=self._playback_update_rates.collisions_fps,
            )
            contact_rate_slider = self.viewer.gui.add_slider(
                "Contact FPS",
                min=0,
                max=120,
                step=5,
                initial_value=self._playback_update_rates.contact_surfaces_fps,
            )

        @vis_checkbox.on_update
        def _(_):
            self.displayVisuals(vis_checkbox.value)

        @col_checkbox.on_update
        def _(_):
            self.displayCollisions(col_checkbox.value)

        @shadows_checkbox.on_update
        def _(_):
            self.displayShadows(shadows_checkbox.value)

        @large_meshes_checkbox.on_update
        def _(_):
            self.setLargeMeshesClickable(large_meshes_checkbox.value)

        @contacts_checkbox.on_update
        def _(_):
            self.displayContactSurfaces(contacts_checkbox.value)

        @visual_rate_slider.on_update
        def _(_):
            self.setPlaybackUpdateRates(visuals=visual_rate_slider.value)

        @collision_rate_slider.on_update
        def _(_):
            self.setPlaybackUpdateRates(collisions=collision_rate_slider.value)

        @contact_rate_slider.on_update
        def _(_):
            self.setPlaybackUpdateRates(contact_surfaces=contact_rate_slider.value)

    def setProblem(self, problem):
        """Set Problem for graph viewer integration.

        Args:
            problem: PyWProblem from pyhpp.manipulation
        """
        self.problem = problem
        self._publish_viewer_snapshot(None, self.problem)

    def setGraph(self, graph):
        """Set constraint graph for graph viewer integration.

        Args:
            graph: PyWGraph from pyhpp.manipulation
        """
        self.graph = graph
        self._publish_viewer_snapshot(self.graph, None)

    def setupReactGraphViewer(self, port: int, host: str = "localhost"):
        """Set the port for the React-based graph viewer.

        Args:
            port: The port number to use for the React viewer.
            host: The host address for the React viewer.
        """
        self._react_graph_viewer_port = port
        self._react_graph_viewer_host = host

    def sendConfigToGraphViewer(self, config=None):
        if config is not None:
            self._graph_thread.sendConfig(config)
        elif self._last_config is not None:
            self._graph_thread.sendConfig(self._last_config)

    def setupWebSocketBridge(self, port: int, host: str = "localhost"):
        """Set the port for the WebSocket-based graph viewer (Qt).

        Args:
            port: The port number to use for the WebSocket viewer.
            host: The host address for the WebSocket viewer.
        """
        self._web_socket_bridge_port = port
        self._web_socket_bridge_host = host

    def setQtGraphViewer(self, choice=True):
        """Set whether to start the Qt-based graph viewer instead of the React-based one.

        Args:
            choice: If True, start the Qt viewer. If False, start the React viewer. Default is True.
        """
        self.start_qt_viewer = choice

    def _publish_viewer_snapshot(self, graph=None, problem=None):
        """Send the current graph/problem snapshot to the React app if available."""
        if self._graph_thread is None or not self._graph_thread.is_alive():
            print("Graph viewer thread not running, cannot publish viewer snapshot.")
            return
        self._graph_thread.send_viewer_snapshot(graph, problem)

    def _launch_graph_viewer(self):
        """Launch hpp-plot graph viewer in separate thread."""
        if self.graph is None:
            print("No constraint graph set. Use viewer.setGraph(graph)")
            return
        if self.problem is None:
            print("No problem set. Use viewer.setProblem(problem)")
            return

        try:
            if self._graph_thread is not None and self._graph_thread.is_alive():
                print("Graph viewer thread is already running")
                return
            from pyhpp_plot import GraphViewerThread

            thread = GraphViewerThread(
                self.graph,
                self.problem,
                self._on_config_generated,
                react_port=self._react_graph_viewer_port,
                react_host=self._react_graph_viewer_host,
                ws_port=self._web_socket_bridge_port,
                ws_host=self._web_socket_bridge_host,
                start_qt_viewer=self.start_qt_viewer,
            )
            self._graph_thread = thread
            thread.start()
        except Exception as exc:
            print(f"Failed to launch graph viewer: {exc}")
            pass

    def _on_config_generated(self, config, label):
        """Called from graph viewer thread when config is generated."""
        self._last_config = config
        self.display(config)

    def playPath(self, path, speed=1):
        """
        Play a path animation (blocking).

        DEPRECATED: Use loadPath() then use GUI controls for playback.

        Args:
            path: The path to play
            speed: Playback speed multiplier (default 1)
        """
        warnings.warn(
            "'playPath' is deprecated since HPP 5.0. "
            "Use loadPath(path) and GUI controls instead.",
            DeprecationWarning,
            stacklevel=2,
        )
        self.loadPath(path)
        self.speed_slider.value = speed
        self._path_player.playing = True
        self._start_path_animation()
        # Block until playback completes (for old API compatibility)
        while self._path_player.playing:
            time.sleep(0.1)

    def setBackgroundColor(self):
        raise NotImplementedError()

    def setCameraTarget(self, target):
        raise NotImplementedError()

    def setCameraPosition(self, position: np.ndarray):
        raise NotImplementedError()

    def setCameraZoom(self, zoom: float):
        raise NotImplementedError()

    def setCameraPose(self, pose: np.ndarray):
        raise NotImplementedError()

    def disableCameraControl(self):
        raise NotImplementedError()

    def enableCameraControl(self):
        raise NotImplementedError()

    def drawFrameVelocities(self, *args, **kwargs):
        raise NotImplementedError()


__all__ = ["Viewer"]

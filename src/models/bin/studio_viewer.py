"""Display the installed AimRT plant in MuJoCo Studio using Filament."""

import argparse
import os
import re
from pathlib import Path
import signal
import select
import socket

import mujoco
import numpy as np
from mujoco.studio import app, launch_native, messages, plugin, sim, ux, viewer_protocol
from mujoco.studio.dear_imgui import dear_imgui as imgui


class RobotViewerApp(app.App):
    def __init__(self, config):
        super().__init__(config)
        self._pan_position = None

    def handle_mouse_events(self):
        # Route ordinary right drags and wheel input after dock layout so the
        # empty workspace can accept them even when ImGui captures the mouse.
        io = imgui.GetIO()
        if (
            io.KeyCtrl
            or not (imgui.IsMouseDown(imgui.MouseButton.Right) or io.MouseWheel)
            or imgui.IsMouseDoubleClicked(imgui.MouseButton.Right)
        ):
            super().handle_mouse_events()

    def build_gui(self):
        super().build_gui()
        io = imgui.GetIO()
        right = imgui.MouseButton.Right
        if not imgui.IsMousePosValid():
            self._pan_position = None
            return
        if io.KeyCtrl or not imgui.IsMouseDown(right):
            self._pan_position = None
        if io.KeyCtrl or not (imgui.IsMouseDown(right) or io.MouseWheel):
            return

        # Append to Studio's existing dock host to distinguish its background
        # from the independently docked Options and Inspector windows.
        imgui.Begin("Dockspace")
        over_scene = (
            not io.WantCaptureMouse
            or imgui.IsWindowHovered(imgui.HoveredFlags.ChildWindows)
        ) and not imgui.IsPopupOpen("", imgui.PopupFlags.AnyPopup)
        imgui.End()

        camera = self.viewer.camera
        pos = io.MousePos
        if over_scene and imgui.IsMouseClicked(right):
            self._pan_position = (pos.x, pos.y)
        if self._pan_position is not None and io.DisplaySize.y > 0:
            x, y = self._pan_position
            self._pan_position = (pos.x, pos.y)
            if (x, y) != self._pan_position:
                self.ux_state.camera_index = ux.set_camera(
                    self.model, camera, ux.TUMBLE_CAMERA_IDX
                )
                action = (
                    mujoco.mjtMouse.mjMOUSE_MOVE_H
                    if io.KeyShift
                    else mujoco.mjtMouse.mjMOUSE_MOVE_V
                )
                mujoco.mjv_moveCamera(
                    self.model,
                    action,
                    (pos.x - x) / io.DisplaySize.y,
                    (pos.y - y) / io.DisplaySize.y,
                    camera,
                )
        if over_scene and io.MouseWheel:
            mujoco.mjv_moveCamera(
                self.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0, io.MouseWheel / 50, camera
            )

    def frame_robot(self):
        camera = self.viewer.camera
        self.ux_state.camera_index = ux.set_camera(
            self.model, camera, ux.TUMBLE_CAMERA_IDX
        )
        camera.lookat[:] = self.data.body("pelvis_link").subtree_com
        camera.distance = 3.05
        camera.azimuth = self.model.vis.global_.azimuth
        camera.elevation = self.model.vis.global_.elevation

    # Frame the robot once, after Studio initializes the model camera.
    @messages.handler(priority=0)
    def on_robot_model(self, _: messages.PostModelEvent):
        self.frame_robot()

    def handle_keyboard_events(self):
        if not imgui.GetIO().WantCaptureKeyboard and imgui.IsKeyPressed(
            imgui.Key.Home, False
        ):
            self.frame_robot()
            return
        super().handle_keyboard_events()


class PlantStatus(plugin.ViewerPlugin):
    def __init__(self):
        self.missing = "Connecting to AimRT..."
        self.displayed = None

    @messages.handler
    def draw(self, _: messages.BuildGuiEvent):
        missing = self.missing
        if missing:
            size = imgui.GetIO().DisplaySize
            imgui.SetNextWindowPos(
                imgui.Vec2(size.x - 16, size.y - 42), 0, imgui.Vec2(1, 1)
            )
            imgui.PushStyleColor(imgui.Col.WindowBg, imgui.Vec4(0.07, 0.10, 0.13, 0.94))
            imgui.PushStyleVar(imgui.StyleVar.WindowPadding, imgui.Vec2(14, 9))
            imgui.PushStyleVar(imgui.StyleVar.WindowRounding, 6.0)
            imgui.Begin(
                "AimRT physics",
                flags=int(imgui.WindowFlags.AlwaysAutoResize)
                | int(imgui.WindowFlags.NoDecoration)
                | int(imgui.WindowFlags.NoInputs)
                | int(imgui.WindowFlags.NoSavedSettings),
            )
            title, _, detail = missing.partition("\n")
            imgui.TextColored(imgui.Vec4(1.0, 0.78, 0.45, 1), title)
            if detail:
                imgui.TextColored(imgui.Vec4(0.90, 0.93, 0.95, 1), detail)
            imgui.End()
            imgui.PopStyleVar(2)
            imgui.PopStyleColor()
        if missing != self.displayed:
            print(f"[Studio] {missing or 'Receiving live physics state'}", flush=True)
            self.displayed = missing


class PlantControls(plugin.SimPlugin):
    def __init__(self, channel, path):
        self.channel = channel
        self.path = str(path)

    def send(self, command):
        try:
            self.channel.sendto(command, self.path)
        except (BlockingIOError, FileNotFoundError, ConnectionRefusedError):
            pass  # The plant may still be starting or already shutting down.

    @messages.handler
    def on_playback(self, event: messages.StepControlSnapshot):
        self.send(b"R" if event.pause_state == sim.PauseState.UNPAUSED else b"P")

    @messages.handler
    def on_pause(self, event: messages.RequestPauseEvent):
        self.send(b"R" if event.pause_state == sim.PauseState.UNPAUSED else b"P")

    @messages.handler
    def on_reset(self, _: messages.ResetEvent):
        self.send(b"K")
        return True

    @messages.handler
    def on_load(self, _: messages.LoadModelEvent):
        # Model selection belongs to the plant launcher.
        return True

    @messages.handler
    def on_step(self, _: messages.SingleStepEvent):
        self.send(b"S")


def run(scene, directory):
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    model = mujoco.MjModel.from_xml_path(str(scene.resolve()))
    data = mujoco.MjData(model)
    state_type = mujoco.mjtState.mjSTATE_INTEGRATION
    nstate = mujoco.mj_stateSize(model, state_type)
    dimensions = re.fullmatch(
        r"([1-9][0-9]*)x([1-9][0-9]*)", os.environ.get("A3_STUDIO_SIZE", "1920x1080")
    )
    if not dimensions:
        raise ValueError("A3_STUDIO_SIZE must be WIDTHxHEIGHT, for example 1920x1080")
    width, height = map(int, dimensions.groups())
    config = viewer_protocol.ViewerConfig(
        width=width,
        height=height,
        title=f"MuJoCo Studio | {scene.parent.name} | AimRT",
        # 4.0.1 presents this Filament pixel target in an SDL desktop window.
        gfx="opengl_headless",
    )
    status = PlantStatus()
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as channel:
        channel.bind(str(directory / "viewer"))
        channel.setblocking(False)
        controls = PlantControls(channel, directory / "plant")
        with launch_native.launch(
            config,
            plugins=[
                RobotViewerApp(
                    app.Config(
                        show_options=True, show_inspector=True, show_view_gizmo=False
                    )
                ),
                status,
                controls,
            ],
        ) as handle:
            while not stopping and handle.is_running():
                select.select([channel], [], [], 0.05)
                packet = None
                while True:
                    try:
                        packet = channel.recv(65536)
                    except BlockingIOError:
                        break
                if packet is not None:
                    groups, payload = packet.split(b"\0", 1)
                    state = np.frombuffer(payload, dtype=np.float64)
                    if state.size != nstate:
                        raise ValueError("Studio and AimRT model state sizes differ")
                    mujoco.mj_setState(model, data, state, state_type)
                    mujoco.mj_forward(model, data)
                    label = (
                        (
                            "Physics waiting for first commands\nMissing: "
                            + groups.decode()
                        )
                        if groups
                        else ""
                    )
                    status.missing = label
                handle.sync(model, data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    run(args.scene, args.directory)

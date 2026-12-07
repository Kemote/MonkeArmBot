# MIT License
# 
# Copyright (c) 2024 <COPYRIGHT_HOLDERS>
# 
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
# 
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
# 
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
# 

import asyncio
import math
import carb
import omni.ext
import omni.kit.app
import omni.physx
import omni.timeline
import omni.usd

from asyncua import Client, ua
from pxr import Tf, Usd, UsdPhysics
from .ui_builder import UIBuilder

# attributes and relationships the OPC UA mapping is built from: editing any of them rebuilds it
WATCHED_PROPERTIES = {"monke:macAddress", "monke:signalName", "monke:device"}
REBUILD_DELAY = 0.5     # seconds without further changes before the mapping is rebuilt


def normalize_mac(text):
    """'28:05:a5:c4:ef:34' or '2805A5C4EF34' -> '28-05-A5-C4-EF-34', the server's format; None if not a MAC."""
    digits = text.strip().replace(":", "").replace("-", "").upper()
    if len(digits) != 12 or any(c not in "0123456789ABCDEF" for c in digits):
        return None
    return "-".join(digits[i:i + 2] for i in range(0, 12, 2))


class UaClient:
    def __init__(self, url="opc.tcp://localhost:4840/monkeArm", ns="urn:monkearm:arm"):
        self.url, self.ns = url, ns
        self.latest = {}          # {prim path: value in radians}
        self._prim_of = {}        # {node: prim path}
        self._task = None

    def start(self, signals):
        """signals: [(mac, signal_name, prim_path)]"""
        self.stop()
        self.latest = {}
        self._task = asyncio.ensure_future(self._run(signals))

    def stop(self):
        if self._task:
            self._task.cancel()
            self._task = None
        self._prim_of = {}

    async def _run(self, signals):
        while True:                                   # reconnect loop
            try:
                async with Client(url=self.url) as client:
                    idx = await client.get_namespace_index(self.ns)
                    prim_of = {client.get_node(ua.NodeId(
                        f"Arm_{mac.replace('-', '')}.{sig}.position", idx)): path
                        for mac, sig, path in signals}
                    # set before subscribing: notifications can arrive while subscribe_data_change awaits
                    self._prim_of = prim_of
                    sub = await client.create_subscription(20, self)
                    nodes = list(prim_of)
                    results = await sub.subscribe_data_change(nodes)
                    for node, result in zip(nodes, results):
                        if isinstance(result, ua.StatusCode):   # node not on the server
                            carb.log_warn(f"OPC UA: no node {node.nodeid.Identifier} for {prim_of[node]}")
                    ok = sum(not isinstance(r, ua.StatusCode) for r in results)
                    carb.log_warn(f"OPC UA: connected to {self.url}, {ok} of {len(nodes)} signals subscribed")
                    while True:
                        await asyncio.sleep(1)

            except asyncio.CancelledError:
                raise

            except Exception as e:
                carb.log_warn(f"OPC UA: {e!r}, retrying")
                await asyncio.sleep(2)

    def datachange_notification(self, node, val, data):
        path = self._prim_of.get(node)
        if path is not None and val is not None:      # None: the server marked the value bad
            self.latest[path] = val


class Extension(omni.ext.IExt):
    """The Extension class"""

    def on_startup(self, ext_id):
        """Method called when the extension is loaded/enabled"""
        carb.log_info(f"on_startup {ext_id}")
        ext_path = omni.kit.app.get_app().get_extension_manager().get_extension_path(ext_id)
        self.usd_ctx = omni.usd.get_context()
        self.stage = None
        self.timeline = omni.timeline.get_timeline_interface()
        self._opc_joints_signals = []   # [(mac, signal name, joint prim path)]
        self._drive_targets = {}        # {joint prim path: drive targetPosition attribute}
        self._opc_client = UaClient()
        self._usd_listener = None       # USD change notice, registered per stage
        self._rebuild_task = None       # pending debounced rebuild

        # UI handler
        self.ui_builder = UIBuilder(window_title="Monke Armbot Controller", menu_path="Window/Monke Armbot Controller",
                                    on_update_macs=self._apply_macs)

        # subscribe to stage and timeline events
        self._stage_sub = self.usd_ctx.get_stage_event_stream().create_subscription_to_pop(self._on_stage_event)
        self._timeline_sub = self.timeline.get_timeline_event_stream().create_subscription_to_pop(self._on_timeline_event)
        self._physx_sub = omni.physx.get_physx_interface().subscribe_physics_on_step_events(self._on_physics_step, pre_step=True, order=0)

        # the stage may already be open (extension enabled late or hot-reloaded): OPENED won't come then
        if self.usd_ctx.get_stage():
            self._setup_stage()

    def _on_stage_event(self, event):
        """Callback for stage events"""
        if event.type == int(omni.usd.StageEventType.OPENED):
            carb.log_info("Stage opened")
            self._setup_stage()
        elif event.type == int(omni.usd.StageEventType.CLOSING):
            self._teardown_stage()

    def _setup_stage(self):
        self._teardown_stage()
        self.stage = self.usd_ctx.get_stage()
        if not self.stage:
            return
        # composed changes from any layer of the stage (sublayers, references, session layer) arrive here
        self._usd_listener = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_objects_changed, self.stage)
        self.update_opc_joints_dict()
        if self._opc_joints_signals:
            self._opc_client.start(self._opc_joints_signals)
        else:
            carb.log_warn("Monke Armbot: no joints with monkeSignalAPI pointing at a monkeMacAddressAPI device")

    def _teardown_stage(self):
        if self._rebuild_task:
            self._rebuild_task.cancel()
            self._rebuild_task = None
        if self._usd_listener:
            self._usd_listener.Revoke()
            self._usd_listener = None
        self._opc_client.stop()
        self._opc_joints_signals.clear()
        self._drive_targets.clear()
        self.ui_builder.set_robots({})      # no stage: empty table
        self.stage = None

    def _on_objects_changed(self, notice, stage):
        """USD change notice. Runs inside the edit, so it only decides whether to schedule a rebuild.

        Drive target writes from the physics step also land here, about 60 times a second;
        they match neither check below and cost almost nothing.
        """
        resynced = notice.GetResyncedPaths()
        changed = notice.GetChangedInfoOnlyPaths()
        # a MAC, signal name or device target edited, authored or removed
        watched = any(p.IsPropertyPath() and p.name in WATCHED_PROPERTIES for p in (*changed, *resynced))
        # prims added or removed, references changed, API schemas applied or removed
        structural = any(p.IsPrimPath() or p.IsAbsoluteRootPath() for p in resynced)
        if watched or structural:
            self._schedule_rebuild()

    def _schedule_rebuild(self):
        """Rebuild once edits stop for REBUILD_DELAY, so a burst of changes reconnects only once."""
        if self._rebuild_task:
            self._rebuild_task.cancel()
        self._rebuild_task = asyncio.ensure_future(self._rebuild_later())

    async def _rebuild_later(self):
        await asyncio.sleep(REBUILD_DELAY)
        self._rebuild_task = None       # so _setup_stage's teardown doesn't cancel this running task
        carb.log_warn("Monke Armbot: stage changed, rebuilding the OPC UA mapping")
        self._setup_stage()

    def _on_timeline_event(self, event):
        pass

    def _on_physics_step(self, dt):
        """Set each joint's drive target to the newest position from OPC UA."""
        for path, rad in self._opc_client.latest.items():
            attr = self._drive_targets.get(path)
            if attr:
                attr.Set(math.degrees(rad))   # the server sends radians, USD angular drives use degrees

    def _apply_macs(self, changes):
        """Write MAC addresses edited in the UI to the session layer. changes: {device prim path: typed MAC}.

        The session layer is the strongest layer and isn't saved with the stage, so this overrides
        the assets' MACs for this session only. The USD change listener sees the edit and rebuilds
        the mapping, which reconnects OPC UA with the new MACs and refreshes the table.
        """
        if not self.stage:
            return
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            for path, text in changes.items():
                mac = normalize_mac(text)
                if mac is None:
                    carb.log_warn(f"Monke Armbot: {text!r} for {path} is not a MAC address, not applied")
                    continue
                prim = self.stage.GetPrimAtPath(path)
                if not (prim and prim.HasAPI("monkeMacAddressAPI")):
                    carb.log_warn(f"Monke Armbot: {path} has no monkeMacAddressAPI, MAC not applied")
                    continue
                prim.GetAttribute("monke:macAddress").Set(mac)
                carb.log_warn(f"Monke Armbot: {path} MAC set to {mac} on the session layer")

    def update_opc_joints_dict(self):
        robots_data = {}                # {device prim path: {"mac": mac}}, one row per device, for the UI
        for prim in self.stage.Traverse():
            if not prim.HasAPI("monkeSignalAPI"):
                continue
            signal_name = prim.GetAttribute("monke:signalName").Get()
            if not signal_name:
                carb.log_warn(f"Monke Armbot: {prim.GetPath()} has no monke:signalName, skipped")
                continue
            for target in prim.GetRelationship("monke:device").GetForwardedTargets():
                target_prim = self.stage.GetPrimAtPath(target)
                if target_prim and target_prim.HasAPI("monkeMacAddressAPI"):
                    mac = target_prim.GetAttribute("monke:macAddress").Get()
                    path = prim.GetPath()
                    self._opc_joints_signals.append((mac, signal_name, path))
                    self._drive_targets[path] = UsdPhysics.DriveAPI(prim, "angular").GetTargetPositionAttr()
                    if target not in robots_data:
                        robots_data[target] = {"mac": mac}

        self.ui_builder.set_robots(robots_data)

    def on_shutdown(self):
        """Method called when the extension is disabled"""
        carb.log_info(f"on_shutdown")

        # clean up UI
        self._teardown_stage()
        self._stage_sub = None
        self._timeline_sub = None
        self._physx_sub = None
        self.ui_builder.cleanup()

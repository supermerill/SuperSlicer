"""Drive the firmware loan and wipe dispatchers from installed pipeline steps.

The writer follows the ordered plan and publishes a closed file. The test
manager calls all phases and checks outputs from the native wipe service.
Neither provider retains borrowed data in its Session.
"""

from contextlib import ExitStack
from dataclasses import replace

from slic3r_api_generated import CVec2d, STEP_GCODE, STEP_WIPETOWER
from slic3r_api import unscaled
from slic3r_extrusion_views import StoredExtrusionEntity
from slic3r_pipeline import PluginPipeline, Session
from steps.execution import GCodePayload, WipeTowerPayload
from steps.wipe_tower import WipeTowerBand


class WriterProbe(PluginPipeline[GCodePayload, Session]):
    """Walk the ordered plan and consume the borrowed firmware's text."""

    def __init__(self):
        """Use the native writer selector and its execution priority."""
        super().__init__("python.test.pipeline.writer", STEP_GCODE, exclusive_group="step_gcode_plugin")

    def pipeline_setup(self, execution):
        """Check the final plan and the firmware loan before writing."""
        payload = execution.payload
        assert payload.print().object_count() > 0 and payload.plan().group_count() > 0
        assert payload.firmware().reader_plugin_id() == "python.test.gcode_reader"
        return Session()

    def pipeline_run(self, execution, session):
        """Write all plan scopes in nesting order and publish only after close."""
        call = execution.call
        payload = execution.payload
        plan, firmware = payload.plan(), payload.firmware()
        path = payload.output_path()
        with open(path, "wb") as stream:
            def write(text):
                """Write one length-delimited chunk unless the host has stopped."""
                call.throw_if_cancelled()
                stream.write(text.encode("utf-8"))

            def event(scope, before):
                """Write an existing opening or closing event subtree."""
                events = scope.events()
                if before and events.has_before():
                    write(firmware.write_event(events.before()))
                if not before and events.has_after():
                    write(firmware.write_event(events.after()))

            write(firmware.begin_print(payload.print(), plan))
            for group in plan.groups():
                write(firmware.begin_group(group))
                event(group, True)
                for layer in group.layer_groups():
                    write(firmware.begin_layer(layer))
                    event(layer, True)
                    for tools in layer.tool_groups():
                        write(firmware.begin_tool_group(tools))
                        event(tools, True)
                        for item in tools.extrusions():
                            write(firmware.write_extrusion(item))
                        event(tools, False)
                        write(firmware.end_tool_group())
                    event(layer, False)
                    write(firmware.end_layer())
                event(group, False)
                write(firmware.end_group())
            event(plan, False)
            write(firmware.end_print())
        payload.publish_reader_source_path(path)
        call.report_warning("Python writer published its Reader source")


class WipeManagerProbe(PluginPipeline[WipeTowerPayload, Session]):
    """Exercise the manager dispatchers without replacing native layouts."""

    def __init__(self, refuse=False):
        """Join the manager's exclusive group for the whole step."""
        suffix = ".refuse" if refuse else ""
        super().__init__("python.test.pipeline.wipe_manager" + suffix, STEP_WIPETOWER,
                         exclusive_group="step_wipetower_plugin")
        self.refuse = refuse

    def pipeline_setup(self, execution):
        """Check that this execution has a plan and at least one provider."""
        payload = execution.payload
        assert payload.print().object_count() > 0 and payload.plan().group_count() > 0
        assert payload.wipe_plugin_count() > 0
        session = Session()
        session.generations = 0
        return session

    def pipeline_run(self, execution, session):
        """Dispatch each phase in order and verify native output geometry."""
        tower, call = execution.payload, execution.call

        def stop():
            """Preserve the host's stop cause rather than inventing a second error."""
            call.throw_if_cancelled()
            raise RuntimeError("wipe dispatch refused the operation")

        providers = range(tower.wipe_plugin_count())
        for index in providers:
            if not tower.edit_wipe(index):
                stop()
        requests = []
        for index in providers:
            if not tower.collect_wipe(index, lambda item: requests.append((index, item)) or True):
                stop()
        assert requests
        requests.sort(key=lambda pair: (
            (pair[1].incoming if pair[1].has_incoming else pair[1].outgoing).group_idx,
            (pair[1].incoming if pair[1].has_incoming else pair[1].outgoing).layer_group_idx,
            (pair[1].incoming if pair[1].has_incoming else pair[1].outgoing).tool_group_idx,
        ))
        storage = call.execution_storage()
        for index, request in requests:
            session.generations += 1
            assert not self.refuse or session.generations == 1
            anchor = request.incoming if request.has_incoming else request.outgoing
            layer = tower.plan().group(anchor.group_idx).layer_group(anchor.layer_group_idx)
            with ExitStack() as owned:
                incoming = owned.enter_context(StoredExtrusionEntity(tower.print().api, storage)) if request.has_incoming else None
                outgoing = owned.enter_context(StoredExtrusionEntity(tower.print().api, storage)) if request.has_outgoing else None
                band = WipeTowerBand(0, unscaled(layer.print_z()), 0.2, CVec2d(0, 0), CVec2d(20, 200),
                                      CVec2d(0, 0), 0.4, incoming, outgoing, 0.4)
                if self.refuse:
                    # The real provider rejects an enabled part whose root is missing.
                    band = replace(band, incoming_root=None, outgoing_root=None)
                if tower.generate_wipe(index, request, band) is None:
                    stop()
                assert any(root is not None and root.child_count() > 0 for root in (incoming, outgoing))
                if incoming is not None and not getattr(session, "checked_exit", False):
                    # One positive-volume incoming line starts at (0, 0) and ends at (20, 0).
                    single_line = replace(request, has_outgoing=False, purge_volume=0.01)
                    exit = tower.generate_wipe(index, single_line, band)
                    assert exit is not None and (exit.x, exit.y) == (20, 0)
                    session.checked_exit = True
        assert session.checked_exit
        call.report_warning("Python wipe manager dispatched every native phase")

    def pipeline_finalize(self, execution, session, status):
        """Record how many dispatches ran before a refused generation was finalized."""
        if self.refuse:
            execution.call.report_warning(f"Python wipe manager finalized after {session.generations} generation")

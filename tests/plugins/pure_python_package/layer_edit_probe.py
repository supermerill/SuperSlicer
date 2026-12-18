"""Write one layer-local event and verify group order and borrowed scratch.

The native test runs a Print through the real ordering and layer editing
steps. On failure the host must stop before exporting or running later groups.
"""

from slic3r_extrusion_views import StoredExtrusionEntity
from slic3r_pipeline import Session
from steps.layer_extrusion_edit import LayerExtrusionEditPlugin


class LayerEditProbe(LayerExtrusionEditPlugin):
    """Append a marker on the first group's event list in the success case, and fail there when requested."""

    def __init__(self, fail):
        """Register separate success and failure providers."""
        super().__init__("python.test.layer_edit." + ("fail" if fail else "ok"))
        self.fail = fail

    def prepare(self, call, batch):
        """Keep names of the assigned locations, never the views themselves."""
        session = Session()
        session.expected = [(group.group_idx, group.layer_group_idx)
                            for group in (batch.group_at(i) for i in range(batch.group_count()))]
        assert len(session.expected) >= 2
        session.index = 0
        session.prepared = False
        return session

    def prepare_groups(self, call, batch, session):
        """Mark the end of the prepare pass, before any edit task."""
        assert session.index == 0
        session.prepared = True

    def edit_group(self, call, group, session, scratch):
        """Visit each group in order and append a marker only on the first one."""
        assert session.prepared and group.index == session.index
        assert (group.group_idx, group.layer_group_idx) == session.expected[group.index]
        assert scratch and scratch != call.execution_storage()
        session.index += 1
        call.report_warning(f"layer group {group.index}")
        if group.index != 0:
            return
        if self.fail:
            raise RuntimeError("layer edit stopped")
        with StoredExtrusionEntity(group.layer.api, scratch) as event:
            event.custom_gcode("; python layer event")
            group.layer.events().append_before_move(event)

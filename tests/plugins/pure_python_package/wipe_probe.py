"""Provide two wipe requests on the same visit to the native manager.

The first request sets the second band's entry. Both requests write a
command marker into the manager's outgoing root without taking ownership.
"""

from slic3r_api_generated import CVec2d
from steps.wipe_tower import WipeTowerAnchor, WipeTowerRequest, WipeTowerWipePlugin


class WipeProbe(WipeTowerWipePlugin):
    """Use the first real tool visit, submitting two copied requests."""

    def __init__(self):
        """Register the installed wipe provider."""
        super().__init__("python.test.wipe")

    def edit(self, call, print, plan):
        """Observe the plan before the native manager gathers requests."""
        assert print.object_count() > 0 and plan.group_count() > 0
        call.report_warning("wipe Python edit")

    def collect(self, call, print, plan, report):
        """Submit two outgoing requests or return immediately on refusal."""
        assert print.object_count() > 0
        for group_index, group in enumerate(plan.groups()):
            for layer_index, layer in enumerate(group.layer_groups()):
                for tool_index, tool in enumerate(layer.tool_groups()):
                    if tool.extrusion_count() == 0:
                        continue
                    anchor = WipeTowerAnchor(group_index, layer_index, tool_index, 0)
                    for request_id in (101, 102):
                        if not report(WipeTowerRequest(request_id, anchor, anchor, False, True, 0.1, False)):
                            return
                    call.report_warning("wipe Python collect")
                    return
        raise RuntimeError("wipe probe found no printable visit")

    def generate(self, call, print, plan, request, band):
        """Check the anchor and inset band, then write the command on the borrowed root."""
        assert request.private_id in (101, 102) and request.has_outgoing and not request.has_incoming
        assert request.purge_volume == 0.1
        anchor = request.outgoing
        tool = plan.group(anchor.group_idx).layer_group(anchor.layer_group_idx).tool_group(anchor.tool_group_idx)
        assert anchor.extrusion_idx == 0 and tool.extrusion_count() > 0
        assert print.object_count() > 0
        assert band.incoming_root is None and band.outgoing_root is not None
        # The test print sets a 20 mm tower with 0.6 mm contour and band lines.
        assert abs(band.min.x - 0.6) < 1e-6 and abs(band.max.x - 19.4) < 1e-6
        assert band.layer_height > 0
        if request.private_id == 102:
            assert band.entry.x == 1 and abs(band.entry.y - 0.6) < 1e-6
        band.outgoing_root.custom_gcode(f"; Python wipe request {request.private_id}\n")
        call.report_warning(f"wipe Python generate {request.private_id}")
        return CVec2d(1, band.entry.y) if request.private_id == 101 else None

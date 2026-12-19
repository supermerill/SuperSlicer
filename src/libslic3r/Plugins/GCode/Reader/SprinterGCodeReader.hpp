///|/ Copyright (c) SuperSlicer 2026 Durand Remi @supermerill
///|/
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/
#ifndef slic3r_Plugins_GCode_Reader_SprinterGCodeReader_hpp_
#define slic3r_Plugins_GCode_Reader_SprinterGCodeReader_hpp_

#include "MarlinGCodeReaderBase.hpp"

/*
Sprinter G-code reader
======================

Sprinter uses M204 P as a single physical acceleration register. Documented
commands follow the command list in Sprinter.pde. Commands not documented by
Sprinter, such as G10, G11, M73, M572, and M900, are reported as unknown.
*/

namespace slic3r_api { namespace GCodeGeneration { namespace Reader {

class SprinterGCodeReader final : public MarlinGCodeReaderBase
{
public:
    explicit SprinterGCodeReader(orchestrator_handle *orchestrator);

protected:
    void process_M204(PluginCall run_context,
                      const run_ctx_gcode_reader &context,
                      GCodeStateTracker &state,
                      const GCodeLineParser::GCodeLine &line) const override;
    std::optional<KnownCommandEffect> known_command_effect(std::string_view command) const override;

private:
    const char *id_impl() const noexcept override;
    const char *name_impl() const noexcept override;
    const char *description_impl() const noexcept override;
    uint32_t probe_impl(std::string_view prefix) const override;
};

}}} // namespace slic3r_api::GCodeGeneration::Reader

#endif // slic3r_Plugins_GCode_Reader_SprinterGCodeReader_hpp_

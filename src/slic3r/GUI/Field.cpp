///|/ Copyright (c) SuperSlicer 2026 Durand R?mi @supermerill
///|/ Copyright (c) Prusa Research 2017 - 2023 Oleksandra Iushchenko @YuSanka, Lukáš Matěna @lukasmatena, Vojtěch Bubník @bubnikv, David Kocík @kocikdav, Enrico Turri @enricoturri1966, Filip Sykala @Jony01, Vojtěch Král @vojtechkral, Tomáš Mészáros @tamasmeszaros
///|/ Copyright (c) 2020 Pascal de Bruijn @pmjdebruijn
///|/ Copyright (c) 2018 - 2020 Martin Loidl @LoidlM
///|/
///|/ PrusaSlicer is released under the terms of the AGPLv3 or higher
///|/ SuperSlicer is released under the terms of the AGPLv3 or higher
///|/

#include "Field.hpp"

#include <regex>

#include <boost/algorithm/string.hpp>
#include <boost/algorithm/string/predicate.hpp>
#include <boost/log/trivial.hpp>

#include <wx/listbook.h>
#include <wx/notebook.h>
#include <wx/numformatter.h>
#include <wx/richtooltip.h>
#include <wx/tooltip.h>

#include "libslic3r/enum_bitmask.hpp"
#include "libslic3r/GCode/Thumbnails.hpp"
#include "libslic3r/Config/PresetBundle.hpp"
#include "libslic3r/Config/PrintConfig.hpp"

#include "BitmapComboBox.hpp"
#include "format.hpp"
#include "GraphDialog.hpp"
#include "GUI.hpp"
#include "GUI_App.hpp"
#include "I18N.hpp"
#include "MainFrame.hpp"
#include "MsgDialog.hpp"
#include "OG_CustomCtrl.hpp"
#include "Plater.hpp"
#include "wxExtensions.hpp"
#ifdef __WXGTK2__
#include <wx/tglbtn.h>
#endif
#include <wx/tokenzr.h>

#include "Widgets/ComboBox.hpp"

#ifdef __WXOSX__
#define wxOSX true
#else
#define wxOSX false
#endif

/*
Field and its specializations turn one configuration option into a GUI editor.
The option definition chooses the widget and supplies its bounds, labels and
display hints; the field parses the user's edit and reports a typed value to
its options group. Validation and change notification are separate from saving
the configuration to a preset or file.

Create fields through the owning group's factory, then use their value and
validation callbacks rather than reading widget text directly. Path fields add
file selection to a string editor; their filter text is UI metadata, not the
value stored for the setting. Widgets stay on the UI thread and belong to their
wxWidgets parent.

Representative direct calls (branches are not a timeline):

    TextField::get_value_by_opt_type()
        |-- get_vector_value()
        |-- set_text_value()
        `-- set_any_value()

    Field::on_change_field()
        |-- m_on_change()
        `-- get_value()
*/

namespace Slic3r :: GUI {

// Return owned display text from borrowed setting data, using its application/plugin catalogue unless marked verbatim.
// Allocation failures propagate without changing setting data.
static wxString translate_option_text(const ConfigOptionDef &option, const std::string &text);

static wxString translate_option_text(const ConfigOptionDef &option, const std::string &text)
{
    return I18N::translate_in_domain(text, option.translation_domain, option.untranslated);
}

wxString double_to_string(double const value, const int max_precision /*= 6*/)
{
// Style_NoTrailingZeroes does not work on OSX. It also does not work correctly with some locales on Windows.
//	return wxNumberFormatter::ToString(value, max_precision, wxNumberFormatter::Style_NoTrailingZeroes);

	wxString s = wxNumberFormatter::ToString(value, /*std::abs(value) < 0.0001 ? 10 :*/ max_precision, wxNumberFormatter::Style_None);

	// The following code comes from wxNumberFormatter::RemoveTrailingZeroes(wxString& s)
	// with the exception that here one sets the decimal separator explicitely to dot.
    // If number is in scientific format, trailing zeroes belong to the exponent and cannot be removed.
    if (s.find_first_of("eE") == wxString::npos) {
        char dec_sep = is_decimal_separator_point() ? '.' : ',';
        const size_t posDecSep = s.find(dec_sep);
	    // No decimal point => removing trailing zeroes irrelevant for integer number.
	    if (posDecSep != wxString::npos) {
		    // Find the last character to keep.
		    size_t posLastNonZero = s.find_last_not_of("0");
            // If it's the decimal separator itself, don't keep it either.
		    if (posLastNonZero == posDecSep)
		        -- posLastNonZero;
		    s.erase(posLastNonZero + 1);
		    // Remove sign from orphaned zero.
		    if (s.compare("-0") == 0)
		        s = "0";
            if (s.Last() == '.')
                s.erase(s.length() -1);
		}
	}

    return s;
}

wxString get_points_string(const std::vector<Vec2d>& values)
{
    wxString ret_str;
	for (size_t i = 0; i < values.size(); ++ i) {
		const Vec2d& el = values[i];
		ret_str += wxString::Format((i == 0) ? "%ix%i" : ", %ix%i", int(el[0]), int(el[1]));
	}
    return ret_str;
}

std::pair<bool, bool> get_strings_points(const wxString &str, double min, double max, std::vector<Vec2d> &out_values)
{
    bool              invalid_val      = false;
    bool              out_of_range_val = false;
    wxStringTokenizer points(str, ",");
    while (points.HasMoreTokens()) {
        wxString          token = points.GetNextToken();
        double            x, y;
        wxStringTokenizer point(token, "x");
        if (point.HasMoreTokens()) {
            wxString x_str = point.GetNextToken();
            if (x_str.ToDouble(&x) && point.HasMoreTokens()) {
                wxString y_str = point.GetNextToken();
                if (y_str.ToDouble(&y) && !point.HasMoreTokens()) {
                    if (min <= x && x <= max && min <= y && y <= max) {
                        out_values.push_back(Vec2d(x, y));
                        continue;
                    }
                    out_of_range_val = true;
                    break;
                }
            }
        }
        invalid_val = true;
        break;
    }
    return {invalid_val, out_of_range_val};
}

const wxBitmapBundle *UndoValueUIManager::enable_bitmap() const {
    if (!has_enable_ui())
        return nullptr;
    assert(m_enable_ui.m_on && m_enable_ui.m_off);
    const wxBitmapBundle *bmp = nullptr;
    if (m_enable_ui.is_hover) {
        if (m_enable_ui.is_checked) {
            bmp = &m_enable_ui.m_on_hover->bmp();
        } else {
            bmp = &m_enable_ui.m_off_hover->bmp();
        }
    } else {
        if (m_enable_ui.is_checked) {
            bmp = &m_enable_ui.m_on->bmp();
        } else {
            bmp = &m_enable_ui.m_off->bmp();
        }
    }
    return bmp;
}

CheckBoxWidget_t *Field::create_enable_widget(wxWindow *parent) {
    assert(!m_enable_widget);
    m_enable_widget = new ::CheckBox(parent == nullptr ? m_parent : parent, "");
    set_enable_tooltip(_L("This Setting can be disabled/enabled by clicking on this checkbox."));
    m_enable_widget->Bind(wxEVT_CHECKBOX, [this](wxCommandEvent e) {
        on_enable_value();
        m_enable_widget->Update();
    });
    return m_enable_widget;
}

Field::~Field()
{
	if (m_on_kill_focus)
		m_on_kill_focus = nullptr;
	if (m_on_change)
		m_on_change = nullptr;
	if (m_back_to_initial_value)
		m_back_to_initial_value = nullptr;
	if (m_back_to_sys_value)
		m_back_to_sys_value = nullptr;
	if (getWindow()) {
		wxWindow* win = getWindow();
		win->Destroy();
		win = nullptr;
	}
}

void Field::PostInitialize()
{

    // initialize m_unit_value
    m_em_unit = em_unit(m_parent);
    parent_is_custom_ctrl = dynamic_cast<OG_CustomCtrl*>(m_parent) != nullptr;

	BUILD();

	// For the mode, when settings are in non-modal dialog, neither dialog nor tabpanel doesn't receive wxEVT_KEY_UP event, when some field is selected.
	// So, like a workaround check wxEVT_KEY_UP event for the Filed and switch between tabs if Ctrl+(1-6) was pressed 
	if (getWindow())
		getWindow()->Bind(wxEVT_KEY_UP, [](wxKeyEvent& evt) {
            if ((evt.GetModifiers() & wxMOD_CONTROL) != 0 && (evt.GetModifiers() & wxMOD_ALT) == 0) {
                MainFrame::ETabType tab_id = MainFrame::ETabType::Any;
                switch (evt.GetKeyCode()) {
                case '1': { tab_id = MainFrame::ETabType::Plater3D; break; }
                case '2': { tab_id = MainFrame::ETabType::PlaterPreview; break; }
                case '3': { tab_id = MainFrame::ETabType::PlaterGcode; break; }
                case '4': { tab_id = MainFrame::ETabType::PrintSettings; break; }
                case '5': { tab_id = MainFrame::ETabType::FilamentSettings; break; }
                case '6': { tab_id = MainFrame::ETabType::PrinterSettings; break; }
#ifdef __APPLE__
				case 'f':
#else /* __APPLE__ */
				case WXK_CONTROL_F:
#endif /* __APPLE__ */
				case 'F': { wxGetApp().plater()->search(false); break; }
			    default: break;
			    }
                if (tab_id < MainFrame::ETabType::Any) {
                    wxGetApp().mainframe->select_tab(tab_id);
                    if (wxGetApp().mainframe->get_layout() == MainFrame::ESettingsLayout::Tabs
                        || wxGetApp().mainframe->get_layout() == MainFrame::ESettingsLayout::Old
                        || tab_id >= MainFrame::ETabType::PrintSettings)
                        // tab panel should be focused for correct navigation between tabs
                        wxGetApp().tab_panel()->SetFocus();
                }
		    }

		    evt.Skip();
	    });
}

// Values of width to alignments of fields
int Field::def_width()			{ return 8; }
int Field::def_width_wider()	{ return 16; }
int Field::def_width_thinner()	{ return 4; }

void Field::on_kill_focus() {
    // call the registered function if it is available
    if (m_on_kill_focus != nullptr)
        m_on_kill_focus(m_opt_key_idx);
}

void Field::on_change_field() {
    //       std::cerr << "calling Field::_on_change \n";
    if (m_on_change != nullptr && !m_disable_change_event) {
        m_on_change(m_opt_key_idx, is_setting_enabled(), get_value());
    }
}

void Field::on_back_to_initial_value() {
    if (m_back_to_initial_value != nullptr && m_is_modified_value)
        m_back_to_initial_value(m_opt_key_idx);
}

void Field::on_back_to_sys_value() {
    if (m_back_to_sys_value != nullptr && m_is_nonsys_value)
        m_back_to_sys_value(m_opt_key_idx);
}

void Field::on_edit_value() {
    if (m_fn_edit_value)
        m_fn_edit_value(m_opt_key_idx);
}

void Field::on_enable_value()
{
    //switch the value of the decorator
    if (has_enable_ui() && is_widget_enabled()) {
        m_enable_ui.is_checked = !m_enable_ui.is_checked;
        // update enable if needed
        if (is_widget_enabled()) {
            widget_enable();
            if (m_enable_ui.is_checked) {
                getWindow()->SetFocus();
            }
        }
        //call update for the setting and the decorator (via tab.cpp). It should update the decoration.
        on_change_field();
    }
}


void Field::set_any_value(const boost::any &value, bool change_event) {
    m_disable_change_event = !change_event;
    set_internal_any_value(value, change_event);
    m_disable_change_event = false;
    // update enable if needed
    if (is_widget_enabled()) {
        widget_enable();
    }
}

wxString Field::get_tooltip_text(const wxString& default_string)
{
    if (m_opt.tooltip.empty())
        return "";
    wxString tooltip_text("");
    wxString tooltip = translate_option_text(m_opt, m_opt.tooltip);
    update_Slic3r_string(tooltip);

    std::string str_opt = m_opt_key_idx.key;
    if (m_opt_key_idx.idx >= 0) {
        str_opt += "[";
        str_opt += std::to_string(m_opt_key_idx.idx);
        str_opt += "]";
    }

    bool newline_after_name = boost::iends_with(str_opt, "_gcode") && str_opt != "binary_gcode";
    if (tooltip.length() > 0)
        tooltip_text = tooltip + "\n" + _L("default value") + "\t: " +
        (newline_after_name ? "\n" : "") + default_string + "\n" +
        _L("parameter name") + "\t: " + str_opt;

    return tooltip_text;
}

wxString Field::get_rich_tooltip_text(const wxString& default_string)
{
    wxString tooltip_text("");
    wxString tooltip = translate_option_text(m_opt, m_opt.tooltip);
    update_Slic3r_string(tooltip);
    std::wstring wtooltip = tooltip.ToStdWstring();
    std::wstring wtooltip_text;
    
    std::string str_opt = m_opt_key_idx.key;
    if (m_opt_key_idx.idx >= 0) {
        str_opt += "[";
        str_opt += std::to_string(m_opt_key_idx.idx);
        str_opt += "]";
    }

    //add "\n" to long tooltip lines
    int length = 0;
    for (int i = 0; i < wtooltip.size(); i++) {
        if (length >= 80 && wtooltip[i] == u' ')
            wtooltip_text.push_back(u'\n');
        else
            wtooltip_text.push_back(wtooltip[i]);
        length++;
        if (wtooltip_text.back() == u'\n')
            length = 0;
    }

    if (tooltip.length() > 0)
        tooltip_text = wtooltip_text + "\n" + _(L("default value")) + ": " +
        (boost::iends_with(str_opt, "_gcode") ? "\n" : "") + default_string;

    return tooltip_text;
}

wxString Field::get_rich_tooltip_title(const wxString& default_string)
{
    std::string str_opt = m_opt_key_idx.key;
    if (m_opt_key_idx.idx >= 0) {
        str_opt += "[";
        str_opt += std::to_string(m_opt_key_idx.idx);
        str_opt += "]";
    }

    return str_opt + ":";
}

void Field::set_tooltip(const wxString& default_string, wxWindow* window) {
    if (window == nullptr)
        window = getWindow();
    if (get_app_config()->get("use_rich_tooltip") == "1") {
        this->m_rich_tooltip_timer.m_value = default_string;
        window->Bind(wxEVT_ENTER_WINDOW, [this, window](wxMouseEvent& event) {
            if (!this->m_rich_tooltip_timer.IsRunning()
#ifdef __WXMSW__
                && wxGetActiveWindow() //don't activate if the currrent app is not the focus. (deactivated for linux as it check the field instead)
#endif /* __WXMSW__ */
                ) {
                this->m_rich_tooltip_timer.m_current_window = window;
                this->m_rich_tooltip_timer.m_is_rich_tooltip_ready = true;
                this->m_rich_tooltip_timer.StartOnce(500);
            }
            });
        window->Bind(wxEVT_LEAVE_WINDOW, [this](wxMouseEvent& event) {
            this->m_rich_tooltip_timer.m_is_rich_tooltip_ready = false;
            wxWindowList tipWindow = this->getWindow()->GetChildren();
            if (tipWindow.size() > 0) {
                wxWindow* tooltipWindow = tipWindow.GetLast()->GetData();
                if (tooltipWindow && tooltipWindow == this->m_rich_tooltip_timer.m_current_rich_tooltip) {
                    tooltipWindow->Hide();// DismissAndNotify();
                }
            }
            });
    } else {
        m_last_tooltip = get_tooltip_text(default_string);
        window->SetToolTip(m_last_tooltip);
    }
}

const wxBitmapBundle *Field::enable_bitmap() const {
    if (!has_enable_ui())
        return nullptr;
    if (!m_is_enable) {
        if (m_enable_ui.is_checked) {
            return &m_enable_ui.m_on_disabled->bmp();
        } else {
            return &m_enable_ui.m_off_disabled->bmp();
        }
    }
    return UndoValueUIManager::enable_bitmap();
}

const wxString *Field::enable_tooltip() const {
    if (!m_enable_ui.is_checked && !m_last_tooltip.empty()) {
        return &m_last_tooltip;
    } else {
        return &m_enable_ui.tooltip;
    }
}

void RichTooltipTimer::Notify() {
    if (this->m_is_rich_tooltip_ready && m_current_window && !m_current_window->HasFocus()
#ifdef __WXMSW__
        && wxGetActiveWindow() //don't activate if the currrent app is not the focus. (deactivated for linux as it check the field instead)
#endif /* __WXMSW__ */
        ) {
        this->m_previous_focus = wxGetActiveWindow()->FindFocus();
        this->m_current_rich_tooltip = nullptr;
        m_field->m_last_tooltip = m_field->get_rich_tooltip_text(this->m_value);
        wxRichToolTip richTooltip(
            m_field->get_rich_tooltip_title(this->m_value),
            m_field->m_last_tooltip);
        richTooltip.SetTimeout(120000, 0);
        richTooltip.ShowFor(m_current_window);
        wxWindowList tipWindow = m_current_window->GetChildren();
        this->m_current_rich_tooltip = tipWindow.GetLast()->GetData();
        this->m_current_rich_tooltip->SetBackgroundColour(wxSystemSettings::GetColour(wxSYS_COLOUR_BACKGROUND));
#ifdef _WIN32
        this->m_current_rich_tooltip->SetForegroundColour(wxGetApp().get_label_clr_default());
#else
        this->m_current_rich_tooltip->SetForegroundColour(wxSystemSettings::GetColour(wxSYS_COLOUR_WINDOWTEXT));
#endif /* _WIN32 */
        this->m_current_rich_tooltip->Bind(wxEVT_LEAVE_WINDOW, [this](wxMouseEvent& event) {
            this->m_is_rich_tooltip_ready = false;
            wxWindowList tipWindow = m_current_window->GetChildren();
            if (tipWindow.size() > 0) {
                wxWindow* tooltipWindow = tipWindow.GetLast()->GetData();
                if (tooltipWindow && tooltipWindow == this->m_current_rich_tooltip) {
                    tooltipWindow->Hide();// DismissAndNotify();
                }
            }
            });
        this->m_current_rich_tooltip->Bind(wxEVT_KILL_FOCUS, [this](wxFocusEvent& event) {
            CallAfter([this]() {
                if (this->m_previous_focus) this->m_previous_focus->SetFocus();
                });
            });
    }
}

bool Field::is_matched(const std::string &string, const std::string &pattern)
{
	std::regex regex_pattern(pattern, std::regex_constants::icase); // use ::icase to make the matching case insensitive like /i in perl
	return std::regex_match(string, regex_pattern);
}

// return the string to set, and bool if there is a nil value
wxString any_to_wxstring(const boost::any &value, const ConfigOptionDef &opt, const int opt_idx)
{
    wxString text_value;
    auto deserialize_vector = [&text_value, &value, &opt](ConfigOptionVectorBase &&writer, bool check_nil = true) {
        // value is a vector<THING>
        writer.set_any(value); // we can't set the indice as we set the whole vector.
        text_value = writer.serialize();
        //replace ',' by ';'
        text_value.Replace(",", ";");
        if (!is_decimal_separator_point()) {
            // adjust to locale: '.' -> ','
            //',' are the decimal separator, transform from '.' from serialization (which happens in C locale)
            text_value.Replace(".", ",");
        }
    };
    // first, easy convert-to one-string
    switch (opt.type) {
    case coFloats: {
        if (opt_idx < 0) {
            deserialize_vector(ConfigOptionFloats());
            break;
        }
    }
    case coPercents: {
        if (opt_idx < 0) {
            deserialize_vector(ConfigOptionPercents());
            break;
        }
    }
    case coFloat:
    case coPercent: {
        text_value = double_to_string(boost::any_cast<double>(value), opt.precision);
        break;
    }
    case coStrings: {
        if (opt_idx < 0) {
            // custom for strings, as we don't need the serialized form, the normal one with ';' in-between is enough
            // (use '\n' for multi-line opt)
            ConfigOptionStrings reader;
            reader.set_any(value, opt_idx);
            std::string good_str;
            for (std::string s : reader.get_values()) {
                //ensure the separator isn't inside, not escaped.
                if (s.find((opt.multiline ? '\n' : ';')) != std::string::npos) {
                    if (opt.multiline) {
                        //if multiline, all \n are escaped (again)
                        boost::replace_all(s, "\\n", "\\\\n");
                        boost::replace_all(s, "\n", "\\n");
                    }
                    // all ";" are escaped
                    boost::replace_all(s, ";","\\;");
                }
                good_str.append(s).append((opt.multiline ? "\n" : ";"));
            }
            if (!good_str.empty())
                good_str.pop_back();
            text_value = good_str;
            break;
        }
    }
    case coString: {
        text_value = boost::any_cast<std::string>(value);
        break;
    }
    case coFloatsOrPercents: {
        if (opt_idx < 0) {
            deserialize_vector(ConfigOptionFloatsOrPercents());
            break;
        }
    }
    case coFloatOrPercent: {
        FloatOrPercent fl_or_per = boost::any_cast<FloatOrPercent>(value);
        text_value               = double_to_string(fl_or_per.value);
        if (fl_or_per.percent)
            text_value.append("%");
        break;
    }
    case coBools: {
        if (opt_idx < 0) {
            deserialize_vector(ConfigOptionBools());
        } else {
            text_value = boost::any_cast<uint8_t>(value) != 0 ? "true" : "false";
        }
        break;
    }
    case coBool: {
        if (opt.is_script)
            text_value = boost::any_cast<uint8_t>(value) != 0 ? "true" : "false";
        else
            text_value = boost::any_cast<bool>(value) ? "true" : "false";
    }
    case coInts: {
        if (opt_idx < 0) {
            deserialize_vector(ConfigOptionInts());
            break;
        }
    }
    case coInt: {
        text_value = wxString::Format(_T("%i"), int(boost::any_cast<int>(value)));
        break;
    }
    case coPoints:
        if (opt_idx < 0) {
            deserialize_vector(ConfigOptionPoints());
            assert(text_value == get_points_string(boost::any_cast<std::vector<Vec2d>>(value)));
            break;
        }
    case coPoint: {
        text_value = get_points_string({boost::any_cast<Vec2d>(value)});
        break;
    }
    default: assert(false);
    }
    return text_value;
}

// return true if the field isn't the same as before
bool TextField::get_vector_value(const wxString &str, ConfigOptionVectorBase &reader)
{
    std::string vector_str = str.ToStdString();
    if (str.size() > 2 && str.at(0) == '[' && str.at(str.size() - 1) == ']') {
        // validate data inside
        // first, remove all spaces
        vector_str = str.SubString(1, str.size() - 1).ToStdString();
    }
    // FIXME: also remove other unwanted chars only "[0-9].-,;" should remain
    boost::erase_all(vector_str, " ");
    bool is_decimal_sep_point = is_decimal_separator_point();
    if (!is_decimal_sep_point) {
        //',' are the decimal separator, transform to '.' for deserialization (which happens in C locale)
        boost::replace_all(vector_str, ",", ".");
    }
    boost::replace_all(vector_str, ";", ",");
    try {
        reader.deserialize(vector_str);
    } catch (std::exception) {}
    std::string good_str = reader.serialize();
    // replace ',' by ';'
    boost::replace_all(good_str, ",", ";");
    if (!is_decimal_sep_point) {
        // adjust to locale: '.' -> ','
        //',' are the decimal separator, transform from '.' from serialization (which happens in C locale)
        boost::replace_all(good_str, ".", ",");
    }
    return (str.ToStdString() != good_str);
}

//TODO move value verification on another methods that won't be called at each value.get()
void TextField::get_value_by_opt_type(wxString &str, const bool check_value /* = true*/)
{
    bool need_update = false;

    // val is needed at the end of this function, for "max_volumetric_speed" || "gap_fill_speed" (bad practice)
    double val = 0;
    switch (m_opt.type) {
    case coInts: // not used yet
        if (m_opt_key_idx.idx < 0) {
            ConfigOptionInts reader;
            need_update = get_vector_value(str, reader);
            m_value     = reader.get_values();
            break;
        } // else: one int on m_opt_key_idx.idx, done below
    case coInt: {
        val = wxAtoi(str);
        m_value = int32_t(val);
        break;
    }
    case coBools: // not used
        if (m_opt_key_idx.idx < 0) {
            ConfigOptionBools reader;
            need_update = get_vector_value(str, reader);
            m_value     = reader.get_values();
            break;
        } // else: one bool on m_opt_key_idx.idx, done below
    case coBool: {
        wxString lower = str;
        lower.LowerCase();
        if (m_opt.is_script || m_opt.type == coBools) {
            m_value = (lower == "true" || lower == "1") ? uint8_t(1) : uint8_t(0);
        } else {
            m_value = lower == "true" || lower == "1";
        }
        break;
    }
    case coPercents: //% are optional & copercents uses cofloats deserialize anyway
    case coFloats:
        if (m_opt_key_idx.idx < 0) {
            ConfigOptionFloats reader;
            need_update = get_vector_value(str, reader);
            m_value     = reader.get_values();
            break;
        }
    case coPercent:
    case coFloat: {
        if (m_opt.type == coPercent && !str.IsEmpty() && str.Last() == '%')
            str.RemoveLast();
        else if (!str.IsEmpty() && str.Last() == '%') {
            if (!check_value) {
                m_value.clear();
                break;
            }

            wxString label = translate_option_text(m_opt, m_opt.full_label.empty() ? m_opt.label : m_opt.full_label);
            show_error(m_parent, format_wxstr(_L("%s doesn't support percentage"), label));
            set_text_value(double_to_string(m_opt.min, m_opt.precision).ToStdString(), true);
            m_value = double(m_opt.min);
            break;
        }

        const char dec_sep     = is_decimal_separator_point() ? '.' : ',';
        const char dec_sep_alt = dec_sep == '.' ? ',' : '.';
        // Replace the first incorrect separator in decimal number
        // see https://github.com/prusa3d/PrusaSlicer/issues/6921
        if (str.Replace(dec_sep_alt, dec_sep, false) != 0)
            set_text_value(str.ToStdString(), false);

        if (str == dec_sep)
            val = 0.0;
        else {
            if (!str.ToDouble(&val)) {
                if (!check_value) {
                    m_value.clear();
                    break;
                }
                val = m_opt.min == INT_MIN ? std::max(0., m_opt.max) : m_opt.min;
                show_error(m_parent, _(L("Invalid numeric input.")));
                set_text_value(double_to_string(val, m_opt.precision).ToStdString(), true);
            }
            if (m_opt.min > val || val > m_opt.max) {
                if (!check_value) {
                    m_value.clear();
                    break;
                }
                if (m_opt_key_idx.key == "extrusion_multiplier") {
                    if (m_value.empty() || boost::any_cast<double>(m_value) != val) {
                        wxString msg_text =
                            format_wxstr(_L("Input value is out of range\n"
                                            "Are you sure that %s is a correct value and that you want to continue?"),
                                         str);
                        //                        wxMessageDialog dialog(m_parent, msg_text, _L("Parameter
                        //                        validation") + ": " + m_opt_key_idx.key, wxICON_WARNING | wxYES | wxNO);
                        WarningDialog dialog(m_parent, msg_text, _L("Parameter validation") + ": " + m_opt_key_idx.key,
                                             wxYES | wxNO);
                        if (dialog.ShowModal() == wxID_NO) {
                            if (m_value.empty()) {
                                if (m_opt.min > val)
                                    val = m_opt.min;
                                if (val > m_opt.max)
                                    val = m_opt.max;
                            } else
                                val = boost::any_cast<double>(m_value);
                            set_text_value(double_to_string(val, m_opt.precision).ToStdString(), true);
                        }
                    }
                } else {
                    show_error(m_parent, _L("Input value is out of range"));
                    if (m_opt.min > val)
                        val = m_opt.min;
                    if (val > m_opt.max)
                        val = m_opt.max;
                    set_text_value(double_to_string(val, m_opt.precision).ToStdString(), true);
                }
            }
        }
        m_value = val;
        break;
    }
    case coStrings:
        if (m_opt_key_idx.idx < 0) {
            //don't remove spaces and things like that
            //don't use reader.deserialize(str.ToStdString()); as the current string isn't escaped.
            std::string              str_to_split = str.ToStdString();
            std::vector<std::string> strings;
            // ensure no in-string ';' to not mess up the split
            boost::replace_all(str_to_split, "\\;", "@$@");
            //split
            boost::split(strings, str_to_split, boost::is_any_of("\n;"));
            //restore extra ';' and '\n'
            for (std::string &line : strings) {
                boost::replace_all(line, "@$@", ";");
                if (this->m_opt.multiline) {
                    boost::replace_all(line, "\\n", "\n");
                    boost::replace_all(line, "\\\n", "\\n");
                }
            }
            // recreate field string
            std::string good_str;
            for (std::string s : strings) {
                boost::replace_all(s, ";", "\\;");
                if (this->m_opt.multiline) {
                    boost::replace_all(s, "\\n", "\n");
                    boost::replace_all(s, "\\\n", "\\n");
                }
                good_str += s + (this->m_opt.multiline ? "\n" : ";");
            }
            if (!good_str.empty())
                good_str.pop_back();
            need_update = (str.ToStdString() != good_str); // mostly true, even when not needed
            m_value     = strings;
            break;
        }
    case coString: m_value = std::string(str.ToUTF8().data()); break;
    case coFloatsOrPercents:
        if (m_opt_key_idx.idx < 0) { // not used yet
            ConfigOptionFloatsOrPercents reader;
            need_update = get_vector_value(str, reader);
            m_value     = reader.get_values();
            break;
        }
    case coFloatOrPercent: {
        bool is_percent = false;
        if (!str.IsEmpty()) {
            //TODO: remove from here, put in config manipualtion
            if ("infill_overlap" == m_opt_key_idx.key && m_last_validated_value != str) {
                bool bad = false;
                if (str.Last() != '%') {
                    is_percent = false;
                    if (str.ToDouble(&val)) {
                        const DynamicPrintConfig &printer_config =
                            wxGetApp().preset_bundle->printers.get_edited_preset().config;
                        const std::vector<double> &nozzle_diameters =
                            printer_config.option<ConfigOptionFloats>("nozzle_diameter")->get_values();
                        double nozzle_diameter = 0;
                        for (double diameter : nozzle_diameters)
                            nozzle_diameter = std::max(nozzle_diameter, diameter);
                        if (val > nozzle_diameter / 2) {
                            bad = true;
                        }
                    }
                } else {
                    is_percent = true;
                    if (str.substr(0, str.size() - 1).ToCDouble(&val)) {
                        if (val >= 50) {
                            bad = true;
                        }
                    }
                }
                if (bad && check_value) {
                    const wxString msg_text = _L("The infill / perimeter encroachment can't be higher than half of the perimeter width.\n"
                        "Are you sure to use this value?");
                    wxMessageDialog dialog(m_parent, msg_text, _L("Parameter validation") + ": " + m_opt_key_idx.key, wxICON_WARNING | wxYES | wxNO);
                    auto ret = dialog.ShowModal();
                    if (ret == wxID_NO) {
                        str                    = from_u8("49%");
                        m_last_validated_value = str;
                        set_text_value(str.ToStdString(), false);
                        str = m_last_validated_value;
                    }
                    m_last_validated_value = str;
                }
            } else if (str.Last() != '%') {
                is_percent             = false;
                const char dec_sep     = is_decimal_separator_point() ? '.' : ',';
                const char dec_sep_alt = dec_sep == '.' ? ',' : '.';
                // Replace the first incorrect separator in decimal number.
                if (str.Replace(dec_sep_alt, dec_sep, false) != 0)
                    set_text_value(str.ToStdString(), false);

                // remove space and "mm" substring, if any exists
                str.Replace(" ", "", true);
                str.Replace("m", "", true);

                if (!str.ToDouble(&val)) {
                    if (!check_value) {
                        m_value.clear();
                        break;
                    }
                    show_error(m_parent, _(L("Invalid numeric input.")));
                    set_any_value(FloatOrPercent{val, is_percent}, true);
                } else {
                    //convert m_value into str to compare
                    FloatOrPercent val_from_m_value = m_value.empty() ? FloatOrPercent{0, false} :
                                                                        boost::any_cast<FloatOrPercent>(m_value);
                    wxString       str_from_m_value = double_to_string(val_from_m_value.value, m_opt.precision);
                    if (val_from_m_value.percent)
                        str_from_m_value += '%';
                    
                    // at least check min, as we can want a 0 min
                    if (m_opt.min > val) {
                        if (!check_value) {
                            m_value.clear();
                            break;
                        }
                        show_error(m_parent, _(L("Input value is out of range")));
                        if (m_opt.min > val)
                            val = m_opt.min;
                        set_any_value(FloatOrPercent{val, is_percent}, true);
                    } else if (m_value.empty() || str != str_from_m_value) {
                        // empty of not equal -> need check
                        bool not_ok = (m_opt.sidetext.rfind("mm/s") != std::string::npos && val > m_opt.max);
                        if (!not_ok && m_opt.max_literal.value != 0 && val != 0) {
                            if (m_opt.max_literal.percent) {
                                const DynamicPrintConfig &printer_config =
                                    wxGetApp().preset_bundle->printers.get_edited_preset().config;
                                const std::vector<double> &nozzle_diameters =
                                    printer_config.option<ConfigOptionFloats>("nozzle_diameter")->get_values();
                                double nozzle_diameter = 0;
                                for (double diameter : nozzle_diameters)
                                    nozzle_diameter = std::max(nozzle_diameter, diameter);
                                if (m_opt.max_literal.value > 0)
                                    not_ok = val > nozzle_diameter * m_opt.max_literal.value;
                                else
                                    not_ok = val < nozzle_diameter * (-m_opt.max_literal.value);
                            } else {
                                if (m_opt.max_literal.value > 0)
                                    not_ok = val > m_opt.max_literal.value;
                                else
                                    not_ok = val < -m_opt.max_literal.value;
                            }
                        }
                        if (not_ok && m_last_validated_value != str) {
                            if (!check_value) {
                                m_value.clear();
                                break;
                            }

                            bool infill_anchors = m_opt.opt_key == "infill_anchor" ||
                                                  m_opt.opt_key == "infill_anchor_max";

                            const std::string sidetext = m_opt.sidetext.rfind("mm/s") != std::string::npos ? "mm/s" : "mm";
                            const wxString stVal = double_to_string(val, m_opt.precision);
                            // TRN %1% = Value, %2% = units
                            const wxString msg_text = format_wxstr(_L("Do you mean %1%%% instead of %1% %2%?\n"
                                "Select YES if you want to change this value to %1%%%, \n"
                                "or NO if you are sure that %1% %2% is a correct value."), stVal, sidetext);
                            WarningDialog dialog(m_parent, msg_text, _L("Parameter validation") + ": " + m_opt_key_idx.key, wxYES | wxNO);
                            if ((!infill_anchors || val > 100) && dialog.ShowModal() == wxID_YES) {
                                str += "%";
                                is_percent             = true;
                                m_last_validated_value = str;
                                set_any_value(FloatOrPercent{val, is_percent}, false /*true*/);
                                str = m_last_validated_value;
                            } else
                                set_any_value(FloatOrPercent{val, is_percent}, false); // it's no needed but can be helpful, when inputted value
                                                         // contained "," instead of "."
                            m_last_validated_value = str;
                        }
                    }
                }
            } else {
                str.ToDouble(&val);
                is_percent = true;
            }
        }

        m_value = FloatOrPercent{val, is_percent};
        break;
    }
    case coPoints: {
        std::vector<Vec2d> out_values;
        str.Replace(" ", wxEmptyString, true);
        if (!str.IsEmpty()) {
            auto [/*bool*/ invalid_val, /*bool*/ out_of_range_val] = get_strings_points(str, m_opt.min, m_opt.max,
                                                                                        out_values);

            if (out_of_range_val) {
                wxString text_value;
                if (!m_value.empty())
                    text_value = get_points_string(boost::any_cast<std::vector<Vec2d>>(m_value));
                set_text_value(text_value.ToStdString(), true);
                show_error(m_parent, _L("Input value is out of range"));
            } else if (invalid_val) {
                wxString text_value;
                if (!m_value.empty())
                    text_value = get_points_string(boost::any_cast<std::vector<Vec2d>>(m_value));
                set_text_value(text_value.ToStdString(), true);
                show_error(m_parent, format_wxstr(_L("Invalid input format. Expected vector of dimensions in the "
                                                     "following format: \"%1%\""),
                                                  "XxY, XxY, ..."));
            }
        }

        m_value = out_values;
        break;
    }

    default: break;
    }

    if (need_update) {
        wxString new_str = any_to_wxstring(m_value, m_opt, m_opt_key_idx.idx);
        set_text_value(new_str.ToStdString());
    }
}

void Field::msw_rescale()
{
	// update em_unit value
	m_em_unit = em_unit(m_parent);
}

void Field::sys_color_changed()
{
#ifdef _WIN32
	if (wxWindow* win = this->getWindow())
		wxGetApp().UpdateDarkUI(win);
#endif
}

template<class T>
bool is_defined_input_value(wxWindow* win, const ConfigOptionType& type)
{
    if (!win || (static_cast<T*>(win)->GetValue().empty() && type != coString && type != coStrings && type != coPoints))
        return false;
    return true;
}

// Build a text widget from the option definition copied into m_opt, using its explicit or virtual preferred width; the parent is borrowed, owns the widget, and creation failures propagate.
void TextCtrl::BUILD() {
    wxSize size((this->m_opt.type == coPercent ? def_width_thinner() : default_width())*m_em_unit, wxDefaultCoord);
    if (m_opt.height >= 0) size.SetHeight(m_opt.height*m_em_unit);
    if (m_opt.width >= 0) size.SetWidth(m_opt.width*m_em_unit);

	wxString text_value = wxString("");

    boost::any anyval = m_opt.default_value->get_any(m_opt_key_idx.idx);
    text_value = any_to_wxstring(m_opt.default_value->get_any(m_opt_key_idx.idx), m_opt, m_opt_key_idx.idx);

    long style = m_opt.multiline ? wxTE_MULTILINE : wxTE_PROCESS_ENTER;
	text_ctrl *temp = new text_ctrl(m_parent, text_value, "", "", wxDefaultPosition, size, style);
    if (parent_is_custom_ctrl && m_opt.height < 0)
        opt_height = (double)temp->GetSize().GetHeight()/m_em_unit;
    temp->SetFont(m_opt.is_code ?
                  Slic3r::GUI::wxGetApp().code_font():
                  Slic3r::GUI::wxGetApp().normal_font());
	wxGetApp().UpdateDarkUI(temp);

    if (! m_opt.multiline && !wxOSX)
		// Only disable background refresh for single line input fields, as they are completely painted over by the edit control.
		// This does not apply to the multi-line edit field, where the last line and a narrow frame around the text is not cleared.
		temp->SetBackgroundStyle(wxBG_STYLE_PAINT);

    if (style & wxTE_PROCESS_ENTER) {
        temp->Bind(wxEVT_TEXT_ENTER, ([this, temp](wxEvent& e)
        {
#if !defined(__WXGTK__)
            e.Skip();
            temp->GetToolTip()->Enable(true);
#endif // __WXGTK__
            EnterPressed enter(this);
            propagate_value();
        }), temp->GetId());
    }

	temp->GetTextCtrl()->Bind(wxEVT_LEFT_DOWN, ([temp](wxEvent& event)
	{
		//! to allow the default handling
		event.Skip();
		//! eliminating the g-code pop up text description
		bool flag = false;
#ifdef __WXGTK__
		// I have no idea why, but on GTK flag works in other way
		flag = true;
#endif // __WXGTK__
		temp->GetToolTip()->Enable(flag);
	}), temp->GetTextCtrl()->GetId());

	temp->Bind(wxEVT_KILL_FOCUS, ([this, temp](wxEvent& e)
	{
		e.Skip();
#if !defined(__WXGTK__)
		temp->GetToolTip()->Enable(true);
#endif // __WXGTK__
        if (!bEnterPressed)
            propagate_value();
	}), temp->GetId());
/*
	// select all text using Ctrl+A
	temp->Bind(wxEVT_CHAR, ([temp](wxKeyEvent& event)
	{
		if (wxGetKeyState(wxKeyCode('A')) && wxGetKeyState(WXK_CONTROL))
			temp->SetSelection(-1, -1); //select all
		event.Skip();
	}));
*/
    // recast as a wxWindow to fit the calling convention
    window = dynamic_cast<wxWindow*>(temp);

    if (m_opt.default_value->is_enabled(m_opt_key_idx.idx)) {
        this->set_tooltip(text_value);
    } else {
        this->set_tooltip(wxString("Disabled (") + text_value + ")");
    }
}

void TextCtrl::set_text_value(const std::string &value, bool change_event)
{
    m_disable_change_event = !change_event;
    dynamic_cast<text_ctrl *>(window)->SetValue(value);
    m_disable_change_event = false;
}

bool TextCtrl::value_was_changed()
{
    if (m_value.empty())
        return true;

    boost::any val = m_value;
    wxString ret_str = static_cast<text_ctrl*>(window)->GetValue();
    // update m_value!
    // ret_str might be changed inside get_value_by_opt_type
    get_value_by_opt_type(ret_str);

    switch (m_opt.type) {
    case coInts:
        if (m_opt_key_idx.idx < 0) {
            return boost::any_cast<std::vector<int>>(m_value) != boost::any_cast<std::vector<int>>(val);
        }
    case coInt:
        return boost::any_cast<int>(m_value) != boost::any_cast<int>(val);
    case coPercents:
    case coFloats:
        if (m_opt_key_idx.idx < 0) {
            return boost::any_cast<std::vector<double>>(m_value) != boost::any_cast<std::vector<double>>(val);
        }
    case coPercent:
    case coFloat: {
        return boost::any_cast<double>(m_value) != boost::any_cast<double>(val);
    }
    case coStrings:
        if (m_opt_key_idx.idx < 0) {
            return boost::any_cast<std::vector<std::string>>(m_value) !=
                   boost::any_cast<std::vector<std::string>>(val);
        }
    case coString:
        return boost::any_cast<std::string>(m_value) != boost::any_cast<std::string>(val);
    case coFloatsOrPercents:
        if (m_opt_key_idx.idx < 0) {
            return boost::any_cast<std::vector<FloatOrPercent>>(m_value) !=
                   boost::any_cast<std::vector<FloatOrPercent>>(val);
        }
    case coFloatOrPercent:
        return boost::any_cast<FloatOrPercent>(m_value) != boost::any_cast<FloatOrPercent>(val);
    case coPoints:
        if (m_opt_key_idx.idx < 0) {
            return boost::any_cast<std::vector<Vec2d>>(m_value) != boost::any_cast<std::vector<Vec2d>>(val);
        } else if (int(boost::any_cast<std::vector<Vec2d>>(m_value).size()) > m_opt_key_idx.idx
                && int(boost::any_cast<std::vector<Vec2d>>(val).size()) > m_opt_key_idx.idx) {
            return boost::any_cast<std::vector<Vec2d>>(m_value)[m_opt_key_idx.idx] !=
                boost::any_cast<std::vector<Vec2d>>(val)[m_opt_key_idx.idx];
        }
    case coPoint:
        return boost::any_cast<Vec2d>(m_value) != boost::any_cast<Vec2d>(val);
    case coBools:
        if (m_opt_key_idx.idx < 0) {
            return boost::any_cast<std::vector<uint8_t>>(m_value) != boost::any_cast<std::vector<uint8_t>>(val);
        } else {
            return boost::any_cast<uint8_t>(m_value) != boost::any_cast<uint8_t>(val);
        }
    case coBool:
        if(m_opt.is_script)
            return boost::any_cast<uint8_t>(m_value) != boost::any_cast<uint8_t>(val);
        else
            return boost::any_cast<bool>(m_value) != boost::any_cast<bool>(val);
    default:
        return true;
    }
}

void TextCtrl::propagate_value()
{
    if (!is_defined_input_value<text_ctrl>(window, m_opt.type) )
		// on_kill_focus() cause a call of OptionsGroup::reload_config(),
		// Thus, do it only when it's really needed (when undefined value was input)
        on_kill_focus();
	else if (value_was_changed())
        on_change_field();
}

void TextCtrl::set_internal_any_value(const boost::any& value, bool change_event/* = false*/) {
    //can be:
    //case coFloat:
    //case coFloats:
    //case coPercent:
    //case coPercents:
    //case coFloatOrPercent:
    //case coFloatsOrPercents:
    //case coString:
    //case coStrings:
    // coBools (if all)
    // coInts (if all)
    // coPoints (if all)
    wxString text_value = any_to_wxstring(value, m_opt, m_opt_key_idx.idx);
    dynamic_cast<text_ctrl *>(window)->SetValue(text_value);

    //is it really needed? i don't think so
    m_disable_change_event = false;

    if (!change_event) {
        wxString ret_str = static_cast<text_ctrl*>(window)->GetValue();
        /* Update m_value to correct work of next value_was_changed().
         * But after checking of entered value, don't fix the "incorrect" value and don't show a warning message,
         * just clear m_value in this case.
         */
        get_value_by_opt_type(ret_str, false);
    }
}

boost::any& TextCtrl::get_value()
{
	wxString ret_str = static_cast<text_ctrl*>(window)->GetValue();
	// update m_value
	get_value_by_opt_type(ret_str);

	return m_value;
}

// Reapply the explicit or virtual text width after updating em units; this mutates a built, parent-owned widget on the GUI thread and lets sizing exceptions propagate.
void TextCtrl::msw_rescale()
{
    Field::msw_rescale();
    wxSize size(default_width() * m_em_unit, wxDefaultCoord);

    if (m_opt.height >= 0)
        size.SetHeight(m_opt.height*m_em_unit);
    else if (parent_is_custom_ctrl && opt_height > 0)
        size.SetHeight(lround(opt_height*m_em_unit));
    if (m_opt.width >= 0) size.SetWidth(m_opt.width*m_em_unit);

    if (size != wxDefaultSize) {
        if (::TextInput* text_input = dynamic_cast<::TextInput*>(window)) {
            text_input->SetCtrlSize(size);
            return;
        }
        wxTextCtrl* field = dynamic_cast<wxTextCtrl*>(window);
        if (parent_is_custom_ctrl)
            field->SetSize(size);
        else
            field->SetMinSize(size);
    }

}

void TextCtrl::widget_enable()  { 
    if (is_setting_enabled()) {
        dynamic_cast<text_ctrl *>(window)->Enable();
    } else {
        widget_disable();
    }
}
void TextCtrl::widget_disable() { dynamic_cast<text_ctrl*>(window)->Disable();}

#ifdef __WXGTK__
void TextCtrl::change_field_value(wxEvent& event)
{
    if ((bChangedValueEvent = (event.GetEventType()==wxEVT_KEY_UP)))
		on_change_field();
    event.Skip();
};
#endif //__WXGTK__

PathCtrl::~PathCtrl()
{
    // The option groups of the tabs (custom controls) place the windows by hand and never give the sizer to a parent
    // sizer, so nobody else frees it: deleting it detaches the windows that are still alive. In the other groups the
    // sizer is added to a parent sizer, which owns it.
    if (parent_is_custom_ctrl)
        delete m_sizer;
}

void PathCtrl::BUILD()
{
    TextCtrl::BUILD();

    m_button = new ScalableButton(m_parent, wxID_ANY, "browse", _L("Browse") + " " + dots, wxDefaultSize, wxDefaultPosition,
                                  wxBU_LEFT | wxBU_EXACTFIT);
    m_button->SetFont(wxGetApp().normal_font());
    m_button->Bind(wxEVT_BUTTON, [this](wxCommandEvent &) { browse(); });

    // Both controls are direct children of the sizer: the layout of the custom controls does not look into nested sizers.
    m_sizer = new wxBoxSizer(wxHORIZONTAL);
    m_sizer->Add(window, 1, wxALIGN_CENTER_VERTICAL);
    m_sizer->Add(m_button, 0, wxALIGN_CENTER_VERTICAL | wxLEFT, 4);
}

int PathCtrl::extra_width() const
{
    return m_button->GetSize().GetWidth();
}

// The sidetext of the option is the wildcard of the dialog, as wxFileDialog writes it ("Name (*.ext)|*.ext|All|*.*").
// It is a filter chosen by the author of the option, so it is neither shown elsewhere nor translated.
// Read the UTF-8 proposal, open a save/open picker with the raw filter and overwrite preference, replace it on selection, and notify around the modal lifetime; parent, definition, and callback are borrowed, false means cancellation, and picker exceptions propagate.
bool PathCtrl::choose_path(wxWindow *parent, const ConfigOptionDef &option, std::string &value,
                           bool defer_overwrite_confirmation, const std::function<void(bool)> &on_modal)
{
    // Notify the field owner while the native picker is open, including when it exits by cancellation or exception.
    struct ModalNotice
    {
        // Retain the borrowed callback and announce entry; the callback must not throw.
        explicit ModalNotice(const std::function<void(bool)> &notify) : notify(notify) { if (notify) notify(true); }
        // Announce that the nested modal window has returned; the callback must not throw.
        ~ModalNotice() { if (notify) notify(false); }

        const std::function<void(bool)> &notify;
    };

    const bool saving = option.gui_type == ConfigOptionDef::GUIType::save_path;

    const boost::filesystem::path current = into_path(from_u8(value));
    wxString folder;
    wxString name;
    boost::system::error_code ec;
    if (boost::filesystem::is_directory(current, ec)) {
        folder = from_path(current);
    } else {
        folder = from_path(current.parent_path());
        name = from_path(current.filename());
    }

    const long style = saving ? wxFD_SAVE | (!defer_overwrite_confirmation && wxGetApp().app_config->get_show_overwrite_dialog() ? wxFD_OVERWRITE_PROMPT : 0) :
                                wxFD_OPEN | wxFD_FILE_MUST_EXIST;
    wxFileDialog dialog(wxGetTopLevelParent(parent), saving ? _L("Save file as:") : _L("Open file:"), folder, name,
                        from_u8(option.sidetext), style);
    {
        ModalNotice notice(on_modal);
        if (dialog.ShowModal() != wxID_OK)
            return false;
    }

    value = into_u8(dialog.GetPath());
    return true;
}

// Use the shared picker for this field's current path, propagate a selection to the option, and report picker exceptions; the field and parent-owned controls are borrowed, cancellation changes nothing, and reported failures do not escape.
void PathCtrl::browse()
{
    try {
        std::string value = into_u8(static_cast<text_ctrl *>(window)->GetValue());
        if (!choose_path(wxGetTopLevelParent(window), m_opt, value, m_defer_overwrite_confirmation, m_on_browse_modal))
            return;
        set_any_value(value, false);
        field_changed();
    } catch (const std::exception &ex) {
        report_browse_error(ex.what());
    } catch (...) {
        report_browse_error("Unknown error while choosing a file.");
    }
}

void PathCtrl::report_browse_error(const std::string &message)
{
    if (m_on_browse_error) {
        m_on_browse_error(message);
        return;
    }
    BOOST_LOG_TRIVIAL(error) << "Choosing a file for '" << m_opt_key_idx.key << "' failed: " << message;
    show_error(window, message);
}
// Set the parent-owned text widget's minimum to one ordinary field width at the current scale; the field must be built and wx sizing failures propagate.
void PathCtrl::set_minimum_width()
{
    window->SetMinSize(wxSize(def_width() * m_em_unit, -1));
}

// Rescale the text box and browse button after DPI changes, then apply the ordinary-width minimum; both controls are parent-owned and wx sizing failures propagate.
void PathCtrl::msw_rescale()
{
    TextCtrl::msw_rescale();
    set_minimum_width();
    m_button->sys_color_changed();
    m_button->InvalidateBestSize();
    m_button->SetSize(m_button->GetBestSize());
}

void PathCtrl::sys_color_changed()
{
    TextCtrl::sys_color_changed();
    m_button->sys_color_changed();
}

void PathCtrl::widget_enable()
{
    TextCtrl::widget_enable();
    m_button->Enable(is_setting_enabled());
}

void PathCtrl::widget_disable()
{
    TextCtrl::widget_disable();
    m_button->Disable();
}


wxWindow* CheckBox::GetNewWin(wxWindow* parent, const wxString& label /*= wxEmptyString*/)
{
#ifdef __WXGTK2__
    int my_em_unit = em_unit(parent);
    //gtk2 can't resize checkboxes, so we are using togglable buttons instead
    if (my_em_unit > 14) {
        wxSize size = wxSize(def_width_thinner() * my_em_unit / 2, def_width_thinner() * my_em_unit / 2);
        auto temp = new wxToggleButton(parent, wxID_ANY, wxString(" "), wxDefaultPosition, size, wxCHK_2STATE);
        // recast as a wxWindow to fit the calling convention
        return dynamic_cast<wxWindow*>(temp);
    }
#endif
    if (wxGetApp().suppress_round_corners())
        return new ::CheckBox(parent, label);
    
    return new ::SwitchButton(parent, label);
}

void CheckBox::SetValue(wxWindow* win, bool value)
{
#ifdef __WXGTK2__
    if (wxToggleButton* tgl = dynamic_cast<wxToggleButton*>(win)) {
        tgl->SetValue(value);
        if (value)
            tgl->SetLabel("X");
        else
            tgl->SetLabel("");
    }
#endif
    if (wxGetApp().suppress_round_corners()) {
        if (::CheckBox* ch_b = dynamic_cast<::CheckBox*>(win)) {
            ch_b->SetValue(value);
            return;
        }else assert(false);
    }
    else {
        if (::SwitchButton* ch_b = dynamic_cast<::SwitchButton*>(win)) {
            ch_b->SetValue(value);
            return;
        }else assert(false);
    }
}

bool CheckBox::GetValue(wxWindow* win)
{
#ifdef __WXGTK2__
    if (wxToggleButton* chk = dynamic_cast<wxToggleButton*>(win))
        return chk->GetValue();
#endif
    if (wxGetApp().suppress_round_corners())
        if(::CheckBox* chk = dynamic_cast<::CheckBox*>(win))
            return chk->GetValue();

    if(::SwitchButton* chk = dynamic_cast<::SwitchButton*>(win))
        return chk->GetValue();

    assert(false);
    return false;
}

void CheckBox::Rescale(wxWindow* win)
{
    if (wxGetApp().suppress_round_corners())
        if(::CheckBox* chk = dynamic_cast<::CheckBox*>(win)) {
            chk->Rescale();
            return;
        }
    if(::SwitchButton* chk = dynamic_cast<::SwitchButton*>(win)) {
        chk->Rescale();
        return;
    }
#ifdef __WXGTK2__
    if (wxToggleButton* chk = dynamic_cast<wxToggleButton*>(win))
        chk->Update();
#endif
}

void CheckBox::SysColorChanged(wxWindow* win)
{
    if (!wxGetApp().suppress_round_corners())
        if(::SwitchButton* chk = dynamic_cast<::SwitchButton*>(win))
            chk->SysColorChange();
}

void CheckBox::BUILD() {
    auto size = wxSize(wxDefaultSize);
	if (m_opt.height >= 0) 
        size.SetHeight(m_opt.height*m_em_unit);
	if (m_opt.width >= 0) 
        size.SetWidth(m_opt.width*m_em_unit);

    bool check_value = m_opt.type == coBool ?
        m_opt.default_value->get_bool() : m_opt.type == coBools ?
        m_opt.default_value->get_bool(m_opt_key_idx.idx) :
        false;

    // Set Label as a string of at least one space simbol to correct system scaling of a CheckBox
    window = GetNewWin(m_parent); //m_opt.is_script ? wxCHK_3STATE : wxCHK_2STATE);
    wxGetApp().UpdateDarkUI(window);
	window->SetFont(wxGetApp().normal_font());
	if (!wxOSX) 
        window->SetBackgroundStyle(wxBG_STYLE_PAINT);
	if (m_opt.readonly) 
        window->Disable();

	CheckBox::SetValue(window, check_value);
    
#ifdef __WXGTK2__
    //gtk2 can't resize checkboxes, so we are using togglable buttons instead
    window->Bind(wxEVT_TOGGLEBUTTON, ([this](wxCommandEvent e) {
        if (wxToggleButton* chk = dynamic_cast<wxToggleButton*>(window)) {
            if (chk->GetValue())
                chk->SetLabel("X");
            else
                chk->SetLabel("");
            on_change_field();
        }
    }), window->GetId());
#else
	window->Bind(wxEVT_CHECKBOX, [this](wxCommandEvent e) {
	    on_change_field();
	});
#endif

    // you need to set the window before the tooltip
    if (m_opt.default_value->is_enabled(m_opt_key_idx.idx)) {
        this->set_tooltip(check_value ? "true" : "false");
    } else {
        this->set_tooltip(check_value ? "Disabled (true)" : "Disabled (false)");
    }
}

void CheckBox::set_bool_value(const bool new_val, bool change_event)
{
    m_disable_change_event = !change_event;
    CheckBox::SetValue(window, new_val);
    m_disable_change_event = false;
}

void CheckBox::set_internal_any_value(const boost::any& value, bool change_event)
{
    //can be coBool and coBools (with idx)
    assert(m_opt.type == coBool || (m_opt.type == coBools && m_opt_key_idx.idx >= 0));
    if (m_opt.is_script) {
        uint8_t val = boost::any_cast<uint8_t>(value);
        if (val == uint8_t(2) && dynamic_cast<wxCheckBox*>(window) != nullptr) // dead code, no more wxCheckBox. have to modify the custom button state to retreive that.
            dynamic_cast<wxCheckBox*>(window)->Set3StateValue(wxCheckBoxState::wxCHK_UNDETERMINED);
        else
            CheckBox::SetValue(window, boost::any_cast<bool>(val != 0));
    } else if (m_opt.type == coBools) {
        CheckBox::SetValue(window, boost::any_cast<uint8_t>(value) != 0);
    } else {
        assert(m_opt.type == coBool);
        CheckBox::SetValue(window, boost::any_cast<bool>(value));
    }
}

boost::any& CheckBox::get_value()
{
	bool value = CheckBox::GetValue(window);
	if (m_opt.type == coBool)
		m_value = static_cast<bool>(value);
	else
		m_value = static_cast<unsigned char>(value);
 	return m_value;
}

void CheckBox::msw_rescale()
{
    Field::msw_rescale();
    window->SetInitialSize(window->GetBestSize());
}

void CheckBox::sys_color_changed()
{
    Field::sys_color_changed();
    if (auto switch_btn = dynamic_cast<::SwitchButton*>(window))
        switch_btn->SysColorChange();
}

void CheckBox::widget_enable() {
    if (is_setting_enabled()) {
        window->Enable();
    } else {
        window->Disable();
    }
}

void CheckBox::widget_disable()
{
    window->Disable();
}

int get_default_int(double min, double max){
    if ( min == -1 || min == 0 )
        return int(min);
    if (max < 1000)
        return int(max);
    if(min > -1000)
        return int(min);
    return int(std::min(max,std::max(min, 0.)));
}

void SpinCtrl::BUILD() {
	auto size = wxSize(def_width() * m_em_unit, wxDefaultCoord);
    if (m_opt.height >= 0) size.SetHeight(m_opt.height*m_em_unit);
    if (m_opt.width >= 0) size.SetWidth(m_opt.width*m_em_unit);

	wxString	text_value = wxString("");
	int			default_value = UNDEF_VALUE;

	switch (m_opt.type) {
	case coInt:
		default_value = m_opt.default_value->get_int();
		break;
	case coInts:
	{
        default_value = m_opt.get_default_value<ConfigOptionInts>()->get_at(m_opt_key_idx.idx);
		break;
	}
	default:
		break;
	}

    if (default_value != UNDEF_VALUE)
        text_value = wxString::Format(_T("%i"), default_value);

    const int min_val = m_opt.min == -FLT_MAX ? (int)0 : (int)m_opt.min;
	const int max_val = m_opt.max < FLT_MAX ? (int)m_opt.max : INT_MAX;

	auto temp = new ::SpinInput(m_parent, text_value, "", wxDefaultPosition, size,
		wxTE_PROCESS_ENTER | wxSP_ARROW_KEYS

		, min_val, max_val, default_value);

#ifdef __WXGTK3__
	wxSize best_sz = temp->GetBestSize();
	if (best_sz.x > size.x)
		temp->SetSize(wxSize(size.x + 2 * best_sz.y, best_sz.y));
#endif //__WXGTK3__
	temp->SetFont(Slic3r::GUI::wxGetApp().normal_font());
    if (!wxOSX) temp->SetBackgroundStyle(wxBG_STYLE_PAINT);
	wxGetApp().UpdateDarkUI(temp);

    if (m_opt.height < 0 && parent_is_custom_ctrl) {
        opt_height = (double)temp->GetSize().GetHeight() / m_em_unit;
    }

	temp->Bind(wxEVT_KILL_FOCUS, ([this](wxEvent& e)
	{
        e.Skip();
        if (bEnterPressed) {
            bEnterPressed = false;
            return;
        }

        propagate_value();
	}));

    temp->Bind(wxEVT_SPINCTRL, ([this](wxCommandEvent& e) {  propagate_value();  }), temp->GetId());

    temp->Bind(wxEVT_TEXT_ENTER, ([this](wxCommandEvent& e)
    {
        e.Skip();
        propagate_value();
        bEnterPressed = true;
    }), temp->GetId());

    temp->Bind(wxEVT_TEXT, [this, temp](wxCommandEvent e) {
		long value;
        if (!e.GetString().ToLong(&value))
            return;
        if (value < INT_MIN || value > INT_MAX)
            tmp_value = UNDEF_VALUE;
        else {
            tmp_value = std::min(std::max((int32_t)value, temp->GetMin()), temp->GetMax());
            // update value for the control only if it was changed in respect to the Min/max values
            if (tmp_value != (int32_t)value) {
                temp->SetValue(tmp_value);
                // But after SetValue() cursor ison the first position
                // so put it to the end of string
                size_t pos = std::to_string(tmp_value).length();
                temp->SetSelection(pos, pos);
            }
        }
    }, temp->GetId());

	// recast as a wxWindow to fit the calling convention
	window = dynamic_cast<wxWindow*>(temp);

    //problem: it has 2 windows, with a child: the mouse enter event won't fire if in children! (also it need the windoww, so put it after)
    if (m_opt.default_value->is_enabled(m_opt_key_idx.idx)) {
        this->set_tooltip(text_value);
    } else {
        this->set_tooltip(wxString("Disabled (") + text_value + ")");
    }
}

void SpinCtrl::set_internal_any_value(const boost::any& value, bool change_event/* = false*/)
{
    tmp_value = boost::any_cast<int32_t>(value);
    m_value = value;
    dynamic_cast<::SpinInput*>(window)->SetValue(tmp_value);
}

boost::any& SpinCtrl::get_value()
{
    ::SpinInput* spin = static_cast<::SpinInput*>(window);

    int32_t value = spin->GetValue();
    return m_value = value;
}

void SpinCtrl::propagate_value()
{
    // check if value was really changed
    if (!m_value.empty() && boost::any_cast<int>(m_value) == tmp_value)
        return;

    if (tmp_value == UNDEF_VALUE) {
        on_kill_focus();
	} else {
        on_change_field();
    }
}

void SpinCtrl::msw_rescale()
{
    Field::msw_rescale();

    auto field = dynamic_cast<::SpinInput*>(window);
    if (parent_is_custom_ctrl)
        field->SetSize(wxSize(def_width() * m_em_unit, lround(opt_height * m_em_unit)));
    else
        field->SetMinSize(wxSize(def_width() * m_em_unit, int(1.9f*field->GetFont().GetPixelSize().y)));
}

#if 1
using choice_ctrl = ::ComboBox;
#else
#ifdef __WXOSX__
static_assert(wxMAJOR_VERSION >= 3, "Use of wxBitmapComboBox on Settings Tabs requires wxWidgets 3.0 and newer");
using choice_ctrl = wxBitmapComboBox;
#else
#ifdef _WIN32
using choice_ctrl = BitmapComboBox;
#else
using choice_ctrl = wxComboBox;
#endif
#endif // __WXOSX__
#endif

void Choice::BUILD() {
    wxSize size(def_width_wider() * m_em_unit, wxDefaultCoord);
    if (m_opt.height >= 0) size.SetHeight(m_opt.height*m_em_unit);
    if (m_opt.width >= 0) size.SetWidth(m_opt.width*m_em_unit);

	choice_ctrl* temp;
    if (m_opt.gui_type != ConfigOptionDef::GUIType::undefined 
        && m_opt.gui_type != ConfigOptionDef::GUIType::select_close) {
        m_is_editable = true;
        temp = new choice_ctrl(m_parent, wxID_ANY, wxString(""), wxDefaultPosition, size, 0, nullptr, wxTE_PROCESS_ENTER | DD_NO_CHECK_ICON);
    }
    else {
#if 0  //#ifdef __WXOSX__
        /* wxBitmapComboBox with wxCB_READONLY style return NULL for GetTextCtrl(),
         * so ToolTip doesn't shown.
         * Next workaround helps to solve this problem
         */
        temp = new choice_ctrl();
        temp->SetTextCtrlStyle(wxTE_READONLY);
        temp->Create(m_parent, wxID_ANY, wxString(""), wxDefaultPosition, size, 0, nullptr);
#else
        temp = new choice_ctrl(m_parent, wxID_ANY, wxString(""), wxDefaultPosition, size, 0, nullptr, wxCB_READONLY | DD_NO_CHECK_ICON);
#endif //__WXOSX__
    }

#ifdef __WXGTK3__
    wxSize best_sz = temp->GetBestSize();
    if (best_sz.x > size.x)
        temp->SetSize(best_sz);
#endif //__WXGTK3__

	temp->SetFont(Slic3r::GUI::wxGetApp().normal_font());
    if (!wxOSX) temp->SetBackgroundStyle(wxBG_STYLE_PAINT);

	// recast as a wxWindow to fit the calling convention
	window = dynamic_cast<wxWindow*>(temp);

    if (m_opt.enum_def) {
        if (auto& labels = m_opt.enum_def->labels(); !labels.empty()) {
            bool localized = m_opt.enum_def->has_labels();
            for (const std::string& el : labels)
                temp->Append(localized ? translate_option_text(m_opt, el) : from_u8(el));
			set_selection();
		}
	}
    this->suppress_scroll();
    temp->Bind(wxEVT_MOUSEWHEEL, [this](wxMouseEvent& e) {
        if (m_suppress_scroll && !m_is_dropped)
            e.StopPropagation();
        else
            e.Skip();
        });
    temp->Bind(wxEVT_COMBOBOX_DROPDOWN, [this](wxCommandEvent&) { m_is_dropped = true; });
    temp->Bind(wxEVT_COMBOBOX_CLOSEUP,  [this](wxCommandEvent&) { m_is_dropped = false; });

    temp->Bind(wxEVT_COMBOBOX,          [this](wxCommandEvent&) {
        //note: on_change_field() is never really called because m_disable_change_event is always true.
        // it should be fixed in a better way, but as modifying how m_disable_change_event is set will need exensive testing
        // on all platform, I add this stop-gap. If you can remove it and let the splash_screen_editor field working, do it!
        if (m_disable_change_event) {
            m_disable_change_event = false;
            on_change_field();
            m_disable_change_event = true;
        }else
            on_change_field(); 
    }, temp->GetId());

    if (m_is_editable) {
        temp->Bind(wxEVT_KILL_FOCUS, [this](wxEvent& e) {
            e.Skip();
            if (!bEnterPressed)
                propagate_value();
        } );

        temp->Bind(wxEVT_TEXT_ENTER, [this](wxEvent& e) {
            EnterPressed enter(this);
            propagate_value();
        } );
    }

    if (m_opt.default_value->is_enabled(m_opt_key_idx.idx)) {
        this->set_tooltip(temp->GetValue());
    } else {
        this->set_tooltip(wxString("Disabled (") + temp->GetValue() + ")");
    }
}

void Choice::propagate_value()
{
    if (m_opt.type == coStrings || m_opt.type == coString) {
        on_change_field();
        return;
    }

    if (is_defined_input_value<choice_ctrl>(window, m_opt.type)) {
        switch (m_opt.type) {
        case coFloatOrPercent:
        {
            FloatOrPercent old_val = !m_value.empty() ? boost::any_cast<FloatOrPercent>(m_value) : FloatOrPercent{};
            if (old_val == boost::any_cast<FloatOrPercent>(get_value()))
                return;
            break;
        }
        case coInt:
        {
            int old_val = !m_value.empty() ? boost::any_cast<int>(m_value) : 0;
            if (old_val == boost::any_cast<int>(get_value()))
                return;
            break;
        }
        default:
        {
            double old_val = !m_value.empty() ? boost::any_cast<double>(m_value) : -99999;
            if (fabs(old_val - boost::any_cast<double>(get_value())) <= 0.0001)
                return;
        }
        }
        on_change_field();
    }
    else
        on_kill_focus();
}

void Choice::suppress_scroll()
{
    m_suppress_scroll = true;
}

void Choice::set_selection()
{
    /* To prevent earlier control updating under OSX set m_disable_change_event to true
     * (under OSX wxBitmapComboBox send wxEVT_COMBOBOX even after SetSelection())
     */
    m_disable_change_event = true;

	wxString text_value = wxString("");

    choice_ctrl* field = dynamic_cast<choice_ctrl*>(window);
	switch (m_opt.type) {
	case coEnum:{
        field->SetSelection(m_opt.default_value->get_int());
		break;
	}
	case coFloat:
	case coPercent:	{
		double val = m_opt.default_value->get_float();
		text_value = val - int(val) == 0 ? wxString::Format(_T("%i"), int(val)) : wxNumberFormatter::ToString(val, 1);
		break;
	}
	case coInt:{
		text_value = wxString::Format(_T("%i"), int(m_opt.default_value->get_int()));
		break;
	}
	case coStrings:{
		text_value = m_opt.get_default_value<ConfigOptionStrings>()->get_at(m_opt_key_idx.idx);
		break;
	}
	case coFloatOrPercent: {
		text_value = double_to_string(m_opt.default_value->get_float(), m_opt.precision);
		if (m_opt.get_default_value<ConfigOptionFloatOrPercent>()->percent)
			text_value += "%";
		break;
	}
    default: break;
	}

	if (!text_value.IsEmpty()) {
        if (auto opt = m_opt.enum_def->value_to_index(into_u8(text_value)); opt.has_value())
            // This enum has a value field of the same content as text_value. Select it.
            field->SetSelection(*opt);
        else
            field->SetValue(text_value);
	}
}

void Choice::set_text_value(const std::string &value, bool change_event) //! Redundant?
{
	m_disable_change_event = !change_event;
    choice_ctrl* field = dynamic_cast<choice_ctrl*>(window);
    if (auto opt = m_opt.enum_def->value_to_index(value); opt.has_value()) {
        // This enum has a value field of the same content as text_value. Select it.
        field->SetSelection(*opt);
    } else {
        field->SetValue(value);
    }
	m_disable_change_event = false;
}

void Choice::set_internal_any_value(const boost::any &value, bool change_event)
{
    // can be
    // GUIType::select_open
    // GUIType::f_enum_open:
    // GUIType::i_enum_open:
    // coEnum
    assert(m_opt.type == coEnum ||
           m_opt.gui_type == ConfigOptionDef::GUIType::select_open ||
           m_opt.gui_type == ConfigOptionDef::GUIType::f_enum_open ||
           m_opt.gui_type == ConfigOptionDef::GUIType::i_enum_open ||
           (m_opt.gui_type == ConfigOptionDef::GUIType::select_close && m_opt.type == coString)
    );

    choice_ctrl* field = dynamic_cast<choice_ctrl*>(window);

	switch (m_opt.type) {
	case coInt:
	case coFloat:
	case coPercent:
	case coFloatOrPercent:
	case coString:
	case coStrings: {
        wxString text_value = any_to_wxstring(value, m_opt, m_opt_key_idx.idx);
        int sel_idx = -1;
        if (m_opt.enum_def) {
            std::optional<int> idx;
            // select_close: try values first.
            if (idx = m_opt.enum_def->value_to_index(into_u8(text_value)); idx.has_value() && m_opt.gui_type == ConfigOptionDef::GUIType::select_close)
                sel_idx = *idx;
            else if (idx = m_opt.enum_def->label_to_index(into_u8(text_value)); idx.has_value())
                sel_idx = *idx;
            else if (idx = m_opt.enum_def->value_to_index(into_u8(text_value)); idx.has_value())
                sel_idx = *idx;
		}

        if (sel_idx >= 0 )
            field->SetSelection(sel_idx);
        else {
            // For editable Combobox under OSX is needed to set selection to -1 explicitly,
            // otherwise selection doesn't be changed
            field->SetSelection(-1);
            field->SetValue(text_value);
        }

        // merill note: i don't like hacks like that. makes the code spagetti
        if (!m_value.empty() && m_opt.opt_key == "fill_density") {
            // If m_value was changed before, then update m_value here too to avoid case 
            // when control's value is already changed from the ConfigManipulation::update_print_fff_config(),
            // but m_value doesn't respect it.
            if (double val; text_value.ToDouble(&val))
                m_value = val;
        }

		break;
	}
	case coEnum: {
        std::optional<int32_t> val = m_opt.enum_def->enum_to_index((int)boost::any_cast<int32_t>(value));
        assert(val.has_value());
        BOOST_LOG_TRIVIAL(debug) << "Set field from key " << m_opt_key_idx.key << " as int "
                                 << boost::any_cast<int32_t>(value) << " modified to "
                                 << (val.has_value() ? *val : -1);
        field->SetSelection(val.has_value() ? *val : 0);
		break;
	}
	default:
		break;
	}
}

//! it's needed for _update_serial_ports()
//Please don't use that on Enum fields it will just break everything
void Choice::set_values(const std::vector<std::string>& values)
{
    assert(m_opt.type != coEnum);
	if (values.empty())
		return;
	m_disable_change_event = true;

// 	# it looks that Clear() also clears the text field in recent wxWidgets versions,
// 	# but we want to preserve it
	auto ww = dynamic_cast<choice_ctrl*>(window);
	auto value = ww->GetValue();
	ww->Clear();
	ww->Append("");
	for (const std::string& el : values)
		ww->Append(from_u8(el));
	ww->SetValue(value);

	m_disable_change_event = false;
}

//Please don't use that on Enum fields it will just break everything
void Choice::set_values(const wxArrayString &values)
{
    assert(m_opt.type != coEnum
        || m_opt.opt_key == "host_type"); //FIXME
	if (values.empty())
		return;

	m_disable_change_event = true;

	// 	# it looks that Clear() also clears the text field in recent wxWidgets versions,
	// 	# but we want to preserve it
	auto ww = dynamic_cast<choice_ctrl*>(window);
	auto value = ww->GetValue();
	ww->Clear();
//	ww->Append("");
	for (const auto &el : values)
		ww->Append(el);
	ww->SetValue(value);

	m_disable_change_event = false;
}

boost::any& Choice::get_value()
{
    choice_ctrl* field = dynamic_cast<choice_ctrl*>(window);

	wxString ret_str = field->GetValue();

	// options from right panel
	std::vector <std::string> right_panel_options{ "support", "pad", "scale_unit" };
	for (auto rp_option: right_panel_options)
		if (m_opt_key_idx.key == rp_option)
			return m_value = boost::any(ret_str);

	if (m_opt.type == coEnum)
        // Closed enum: The combo box item index returned by the field must be convertible to an enum value.
        m_value = m_opt.enum_def->index_to_enum(field->GetSelection());
    else if (m_opt.gui_type == ConfigOptionDef::GUIType::f_enum_open ||
             m_opt.gui_type == ConfigOptionDef::GUIType::i_enum_open) {
        // Open enum: The combo box item index returned by the field
        const int ret_enum = field->GetSelection();
        if (m_opt.enum_def->has_values() && (m_opt.type == coString || m_opt.type == coStrings) && ret_enum >= 0 &&
            ret_enum < int(m_opt.enum_def->values().size())) {
            m_value = m_opt.enum_def->value(ret_enum);
        } else if (ret_enum < 0 || !m_opt.enum_def->has_values() || m_opt.type == coStrings ||
                   (into_u8(ret_str) != m_opt.enum_def->value(ret_enum) &&
                    ret_str != translate_option_text(m_opt, m_opt.enum_def->label(ret_enum)))) {
            // modifies ret_string!
            get_value_by_opt_type(ret_str);
        } else if (m_opt.type == coFloatOrPercent) {
            m_value = FloatOrPercent{string_to_double_decimal_point(m_opt.enum_def->value(ret_enum)),
                                     (m_opt.enum_def->value(ret_enum).find('%') != std::string::npos)};
        } else if (m_opt.type == coInt) {
            m_value = atoi(m_opt.enum_def->value(ret_enum).c_str());
        } else {
            m_value = string_to_double_decimal_point(m_opt.enum_def->value(ret_enum));
        }
    } else if (m_opt.gui_type == ConfigOptionDef::GUIType::select_close && m_opt.type == coString) {
        assert(m_opt.enum_def->has_values());
        int enum_int = field->GetSelection();
        if (m_opt.enum_def->has_values() && (m_opt.type == coString || m_opt.type == coStrings) && enum_int >= 0 &&
            enum_int < int(m_opt.enum_def->values().size())) {
            m_value = m_opt.enum_def->value(enum_int);
        } else {
            std::optional<int> maybe_enum_int = m_opt.enum_def->label_to_index(into_u8(ret_str));
            if (maybe_enum_int && m_opt.enum_def->has_values() && (m_opt.type == coString || m_opt.type == coStrings) &&
                (*maybe_enum_int) >= 0 && (*maybe_enum_int) < int(m_opt.enum_def->values().size())) {
                m_value = m_opt.enum_def->value((*maybe_enum_int));
            } else {
                assert(false);
                m_value = field->GetValue();
            }
        }
    } else {
        // modifies ret_string!
        get_value_by_opt_type(ret_str);
    }

	return m_value;
}

void Choice::widget_enable() {
    if (is_setting_enabled()) {
        dynamic_cast<choice_ctrl *>(window)->Enable();
    } else {
        widget_disable();
    }
}

void Choice::widget_disable() { dynamic_cast<choice_ctrl*>(window)->Disable(); }

void Choice::msw_rescale()
{
    Field::msw_rescale();

    choice_ctrl* field = dynamic_cast<choice_ctrl*>(window);
#ifdef __WXOSX__
    const wxString selection = field->GetValue();// field->GetString(index);

	/* To correct scaling (set new controll size) of a wxBitmapCombobox
	 * we need to refill control with new bitmaps. So, in our case :
	 * 1. clear control
	 * 2. add content
	 * 3. add scaled "empty" bitmap to the at least one item
	 */
    field->Clear();
    wxSize size(wxDefaultSize);
    size.SetWidth((m_opt.width > 0 ? m_opt.width : def_width_wider()) * m_em_unit);

    // Set rescaled min height to correct layout
    field->SetMinSize(wxSize(-1, int(1.5f*field->GetFont().GetPixelSize().y + 0.5f)));
    // Set rescaled size
    field->SetSize(size);

    if (m_opt.enum_def) {
        if (auto& labels = m_opt.enum_def->labels(); !labels.empty()) {
            const bool localized = m_opt.enum_def->has_labels();
            for (const std::string& el : labels)
                field->Append(localized ? translate_option_text(m_opt, el) : from_u8(el));

            if (auto opt = m_opt.enum_def->label_to_index(into_u8(selection)); opt.has_value())
                // This enum has a value field of the same content as text_value. Select it.
                field->SetSelection(*opt);
            else
                field->SetValue(selection);
        }
    }
#else
#ifdef _WIN32
    field->Rescale();
#endif
    auto size = wxSize(def_width_wider() * m_em_unit, wxDefaultCoord);
    if (m_opt.height >= 0) size.SetHeight(m_opt.height * m_em_unit);
    if (m_opt.width >= 0) size.SetWidth(m_opt.width * m_em_unit);

    if (parent_is_custom_ctrl)
        field->SetSize(size);
    else
        field->SetMinSize(size);
#endif
}

void ColourPicker::BUILD()
{
	auto size = wxSize(def_width() * m_em_unit, wxDefaultCoord);
    if (m_opt.height >= 0) size.SetHeight(m_opt.height*m_em_unit);
    if (m_opt.width >= 0) size.SetWidth(m_opt.width*m_em_unit);

	// Validate the color
    wxColour clr = wxTransparentColour;
    if (m_opt.type == coStrings)
        clr = wxColour{wxString{m_opt.get_default_value<ConfigOptionStrings>()->get_at(m_opt_key_idx.idx)}};
    if (m_opt.type == coString)
        clr = wxColour{wxString{m_opt.get_default_value<ConfigOptionString>()->value}};
    if (m_opt.type == coInts)
        clr = wxColour{(unsigned long) m_opt.get_default_value<ConfigOptionInts>()->get_at(m_opt_key_idx.idx)};
    if (m_opt.type == coInt)
        clr = wxColour{(unsigned long) m_opt.get_default_value<ConfigOptionInt>()->value};
    if (!clr.IsOk())
        clr = wxTransparentColour;

	auto temp = new wxColourPickerCtrl(m_parent, wxID_ANY, clr, wxDefaultPosition, size);
    if (parent_is_custom_ctrl && m_opt.height < 0)
        opt_height = (double)temp->GetSize().GetHeight() / m_em_unit;
    temp->SetFont(Slic3r::GUI::wxGetApp().normal_font());
    if (!wxOSX) temp->SetBackgroundStyle(wxBG_STYLE_PAINT);

	wxGetApp().UpdateDarkUI(temp->GetPickerCtrl());

	// 	// recast as a wxWindow to fit the calling convention
	window = dynamic_cast<wxWindow*>(temp);

    window->Bind(wxEVT_COLOURPICKER_CHANGED, ([this](wxCommandEvent e) { on_change_field(); }), window->GetId());

    if (m_opt.default_value->is_enabled(m_opt_key_idx.idx)) {
        this->set_tooltip(clr.GetAsString());
    } else {
        this->set_tooltip(wxString("Disabled (") + clr.GetAsString() + ")");
    }
}

void ColourPicker::set_undef_value(wxColourPickerCtrl* field)
{
    field->SetColour(wxTransparentColour);

    wxButton* btn = dynamic_cast<wxButton*>(field->GetPickerCtrl());
    wxBitmap bmp = btn->GetBitmap();
    wxMemoryDC dc(bmp);
    if (!dc.IsOk()) return;
    dc.SetTextForeground(*wxWHITE);
    dc.SetFont(wxGetApp().normal_font());

    const wxRect rect = wxRect(0, 0, bmp.GetWidth(), bmp.GetHeight());
    dc.DrawLabel("undef", rect, wxALIGN_CENTER_HORIZONTAL|wxALIGN_CENTER_VERTICAL);

    dc.SelectObject(wxNullBitmap);
    btn->SetBitmapLabel(bmp);
}

void ColourPicker::set_internal_any_value(const boost::any &value, bool change_event)
{
    std::string str_value;
    if (this->m_opt.type == coStrings && m_opt_key_idx.idx < 0) {
        assert(false); // shouldn't happen. or need to be tested
        auto vec_str = boost::any_cast<std::vector<std::string>>(value);
        if (!vec_str.empty()) {
            str_value = vec_str.front();
        } else {
            str_value = this->m_opt.get_default_value<ConfigOptionStrings>()->get_at(size_t(-1));
        }
    } else if (this->m_opt.type == coString || this->m_opt.type == coStrings ||
               this->m_opt.type == coGraph || this->m_opt.type == coGraphs) {
        str_value = boost::any_cast<std::string>(value);
    }
    // can be ConfigOptionDef::GUIType::color
    const wxString clr_str(str_value);
    auto field = dynamic_cast<wxColourPickerCtrl*>(window);

    wxColour clr(clr_str);
    if (clr_str.IsEmpty() || !clr.IsOk())
        set_undef_value(field);
    else
        field->SetColour(clr);
}

boost::any& ColourPicker::get_value()
{
	auto colour = static_cast<wxColourPickerCtrl*>(window)->GetColour();
    m_value = (colour == wxTransparentColour) ? std::string("") : encode_color(ColorRGB(colour.Red(), colour.Green(), colour.Blue()));
	return m_value;
}

void ColourPicker::msw_rescale()
{
    Field::msw_rescale();

	wxColourPickerCtrl* field = dynamic_cast<wxColourPickerCtrl*>(window);
    auto size = wxSize(def_width() * m_em_unit, wxDefaultCoord);
    if (m_opt.height >= 0)
        size.SetHeight(m_opt.height * m_em_unit);
    else if (parent_is_custom_ctrl && opt_height > 0)
        size.SetHeight(lround(opt_height * m_em_unit));
    if (m_opt.width >= 0) size.SetWidth(m_opt.width * m_em_unit);
    if (parent_is_custom_ctrl)
        field->SetSize(size);
    else
        field->SetMinSize(size);

    if (field->GetColour() == wxTransparentColour)
        set_undef_value(field);
}

void ColourPicker::sys_color_changed()
{
#ifdef _WIN32
    if (wxWindow* win = this->getWindow())
        if (wxColourPickerCtrl* picker = dynamic_cast<wxColourPickerCtrl*>(win))
            wxGetApp().UpdateDarkUI(picker->GetPickerCtrl(), true);
#endif
}


void GraphButton::BUILD()
{
    wxSize size(def_width() * m_em_unit, wxDefaultCoord);
    if (m_opt.height >= 0) size.SetHeight(m_opt.height*m_em_unit);
    if (m_opt.width >= 0) size.SetWidth(m_opt.width*m_em_unit);

    assert(m_opt.type == coGraph || m_opt.type == coGraphs);
    if (m_opt.type == coGraphs) {
        current_value = m_opt.get_default_value<ConfigOptionGraphs>()->get_at(m_opt_key_idx.idx);
    } else if (m_opt.type == coGraph) {
        current_value = m_opt.get_default_value<ConfigOptionGraph>()->value;
    }

    wxSize bitmap_size = size;
    if (bitmap_size.GetWidth() > 0 && bitmap_size.GetHeight() <= 0) {
        bitmap_size.SetHeight(bitmap_size.GetWidth() / 2);
    } else if (bitmap_size.GetWidth() <= 0) {
        bitmap_size.Set(40, 20);
    }
    GraphBitmapButton* bt_widget = new GraphBitmapButton(m_parent, bitmap_size);//, wxID_ANY, _L("Edit graph"), wxDefaultPosition, size);
    if (parent_is_custom_ctrl && m_opt.height < 0)
        opt_height = (double)bt_widget->GetSize().GetHeight() / m_em_unit;
    bt_widget->SetFont(Slic3r::GUI::wxGetApp().normal_font());
    if (!wxOSX) bt_widget->SetBackgroundStyle(wxBG_STYLE_PAINT);

    wxGetApp().UpdateDarkUI(bt_widget);

    window = bt_widget;

    //window->Bind(wxEVT_COLOURPICKER_CHANGED, ([this](wxCommandEvent e) { on_change_field(); }), window->GetId());
    
    bt_widget->Bind(wxEVT_BUTTON, ([this](wxCommandEvent &e) {
        GraphSettings settings;
        assert(m_opt.graph_settings);
        if (m_opt.graph_settings) {
            settings = *m_opt.graph_settings;
        } else {
            settings.title       = I18N::translate_utf8_in_domain(
                m_opt.full_label.empty() ? m_opt.label : m_opt.full_label, m_opt.translation_domain, m_opt.untranslated);
            settings.description = I18N::translate_utf8_in_domain(m_opt.tooltip, m_opt.translation_domain, m_opt.untranslated);
            settings.x_label     = "";
            settings.y_label     = "";
            settings.null_label  = L("No values");
            settings.label_min_x = L("Minimum x");
            settings.label_max_x = L("Maximum x");
            settings.label_min_y = L("Minimum y");
            settings.label_max_y = L("Maximum y");
            settings.min_x       = 0;
            settings.max_x       = 1000;
            settings.step_x      = 0.1;
            settings.min_y       = 0;
            settings.max_y       = 1000;
            settings.step_y      = 0.1;
            settings.allowed_types = {GraphData::GraphType::LINEAR, GraphData::GraphType::SPLINE, GraphData::GraphType::SQUARE};
        }
        if (!settings.has_reset_vals) {
            if (this->m_opt.type == coGraphs)
                settings.reset_vals = m_opt.get_default_value<ConfigOptionGraphs>()->get_at(m_opt_key_idx.idx);
            if (this->m_opt.type == coGraph)
                settings.reset_vals = m_opt.get_default_value<ConfigOptionGraph>()->value;
        }
        GraphDialog dlg(this->window, current_value, settings);
        if (dlg.ShowModal() == wxID_OK) {
            m_value = current_value = dlg.get_data();
            this->window->update_bitmap(settings, current_value);
            this->on_change_field();
        }
    }));
    if (m_opt.default_value->is_enabled(m_opt_key_idx.idx)) {
        this->set_tooltip(current_value.serialize());
    } else {
        this->set_tooltip(wxString("Disabled (") + current_value.serialize() + ")");
    }

    
    if (this->m_opt.graph_settings) {
        this->window->update_bitmap(*this->m_opt.graph_settings, current_value);
    }
}

void GraphButton::set_internal_any_value(const boost::any &value, bool change_event)
{
    // can be ConfigOptionDef::GUIType::color
    if (this->m_opt.type == coGraphs && m_opt_key_idx.idx < 0) {
        assert(false); // shouldn't happen. or need to be tested
        std::vector<GraphData> graphs = boost::any_cast<std::vector<GraphData>>(value);
        assert(!graphs.empty());
        if (!graphs.empty()) {
            assert(m_opt_key_idx.idx <graphs.size());
            m_value = current_value = graphs[m_opt_key_idx.idx <graphs.size() ? m_opt_key_idx.idx : 0];
            if (this->m_opt.graph_settings) {
                this->window->update_bitmap(*this->m_opt.graph_settings, current_value);
            }
        }
    } else if (this->m_opt.type == coGraph || this->m_opt.type == coGraphs) {
        m_value = current_value = boost::any_cast<GraphData>(value);
        if (this->m_opt.graph_settings) {
            this->window->update_bitmap(*this->m_opt.graph_settings, current_value);
        }
    }
}

boost::any& GraphButton::get_value()
{
    m_value = current_value;
    return m_value;
}

void GraphButton::msw_rescale()
{
    Field::msw_rescale();

    GraphBitmapButton* field = window;
    auto size = wxSize(def_width() * m_em_unit, wxDefaultCoord);
    if (m_opt.height >= 0)
        size.SetHeight(m_opt.height * m_em_unit);
    else if (parent_is_custom_ctrl && opt_height > 0)
        size.SetHeight(lround(opt_height * m_em_unit));
    if (m_opt.width >= 0) size.SetWidth(m_opt.width * m_em_unit);
    if (parent_is_custom_ctrl)
        field->SetSize(size);
    else
        field->SetMinSize(size);

}

void GraphButton::sys_color_changed()
{
#ifdef _WIN32
    if (wxWindow* win = this->getWindow())
        if (wxButton* bt = dynamic_cast<wxButton*>(win))
            wxGetApp().UpdateDarkUI(bt);
#endif
}

PointCtrl::~PointCtrl()
{
    if (sizer && sizer->IsEmpty()) {
        delete sizer;
        sizer = nullptr;
    }
}

void PointCtrl::BUILD()
{
	auto temp = new wxBoxSizer(wxHORIZONTAL);

    const wxSize field_size(4 * m_em_unit, -1);

    Vec2d default_pt;
    if (m_opt.type == coPoint) {
        default_pt = m_opt.get_default_value<ConfigOptionPoint>()->value;
    } else { // coPoints
        assert(m_opt.type == coPoints);
        default_pt = m_opt.get_default_value<ConfigOptionPoints>()->get_at(0);
    }
    double val = default_pt.x();
	wxString X = val - int(val) == 0 ? wxString::Format(_T("%i"), int(val)) : wxNumberFormatter::ToString(val, 2, wxNumberFormatter::Style_None);
	val = default_pt(1);
	wxString Y = val - int(val) == 0 ? wxString::Format(_T("%i"), int(val)) : wxNumberFormatter::ToString(val, 2, wxNumberFormatter::Style_None);

	long style = wxTE_PROCESS_ENTER;
	x_textctrl = new text_ctrl(m_parent, X, "", "", wxDefaultPosition, field_size, style);
	y_textctrl = new text_ctrl(m_parent, Y, "", "", wxDefaultPosition, field_size, style);
    if (parent_is_custom_ctrl && m_opt.height < 0)
        opt_height = (double)x_textctrl->GetSize().GetHeight() / m_em_unit;

    x_textctrl->SetFont(Slic3r::GUI::wxGetApp().normal_font());
	if (!wxOSX) x_textctrl->SetBackgroundStyle(wxBG_STYLE_PAINT);
	y_textctrl->SetFont(Slic3r::GUI::wxGetApp().normal_font());
	if (!wxOSX) y_textctrl->SetBackgroundStyle(wxBG_STYLE_PAINT);

    wxSize label_sz = wxSize(int(field_size.x / 2), field_size.y);
	auto static_text_x = new wxStaticText(m_parent, wxID_ANY, "x : ", wxDefaultPosition, label_sz, wxALIGN_RIGHT);
    auto static_text_y = new wxStaticText(m_parent, wxID_ANY, "y : ", wxDefaultPosition, label_sz, wxALIGN_RIGHT);
	static_text_x->SetFont(Slic3r::GUI::wxGetApp().normal_font());
	static_text_x->SetBackgroundStyle(wxBG_STYLE_PAINT);
	static_text_y->SetFont(Slic3r::GUI::wxGetApp().normal_font());
	static_text_y->SetBackgroundStyle(wxBG_STYLE_PAINT);

	wxGetApp().UpdateDarkUI(x_textctrl);
	wxGetApp().UpdateDarkUI(y_textctrl);
	wxGetApp().UpdateDarkUI(static_text_x, false, true);
	wxGetApp().UpdateDarkUI(static_text_y, false, true);

	temp->Add(static_text_x);
	temp->Add(x_textctrl);
	temp->Add(static_text_y);
	temp->Add(y_textctrl);

    x_textctrl->Bind(wxEVT_TEXT_ENTER, ([this](wxCommandEvent e) { propagate_value(x_textctrl); }), x_textctrl->GetId());
	y_textctrl->Bind(wxEVT_TEXT_ENTER, ([this](wxCommandEvent e) { propagate_value(y_textctrl); }), y_textctrl->GetId());

    x_textctrl->Bind(wxEVT_KILL_FOCUS, ([this](wxEvent& e) { e.Skip(); propagate_value(x_textctrl); }), x_textctrl->GetId());
    y_textctrl->Bind(wxEVT_KILL_FOCUS, ([this](wxEvent& e) { e.Skip(); propagate_value(y_textctrl); }), y_textctrl->GetId());

	// 	// recast as a wxWindow to fit the calling convention
	sizer = dynamic_cast<wxSizer*>(temp);

    if (m_opt.default_value->is_enabled(m_opt_key_idx.idx)) {
        this->set_tooltip(X + ", " + Y, x_textctrl);
        this->set_tooltip(X + ", " + Y, y_textctrl);
    } else {
        this->set_tooltip(wxString("Disabled (") + X + ", " + Y + ")", x_textctrl);
        this->set_tooltip(wxString("Disabled (") + X + ", " + Y + ")", y_textctrl);
    }
}

void PointCtrl::msw_rescale()
{
    Field::msw_rescale();

    wxSize field_size(4 * m_em_unit, -1);

    if (parent_is_custom_ctrl) {
        field_size.SetHeight(lround(opt_height * m_em_unit));
        x_textctrl->SetSize(field_size);
        y_textctrl->SetSize(field_size);
    }
    else {
        x_textctrl->SetMinSize(field_size);
        y_textctrl->SetMinSize(field_size);
    }
}

void PointCtrl::sys_color_changed()
{
#ifdef _WIN32
    for (wxSizerItem* item: sizer->GetChildren())
        if (item->IsWindow())
            wxGetApp().UpdateDarkUI(item->GetWindow());
#endif
}

bool PointCtrl::value_was_changed(text_ctrl* win)
{
	if (m_value.empty())
		return true;

	boost::any val = m_value;
	// update m_value!
	get_value();

	return boost::any_cast<Vec2d>(m_value) != boost::any_cast<Vec2d>(val);
}

void PointCtrl::propagate_value(text_ctrl* win)
{
    if (win->GetValue().empty())
        on_kill_focus();
	else if (value_was_changed(win))
        on_change_field();
}

void PointCtrl::set_vec2d_value(const Vec2d& value)
{
	double val = value(0);
	x_textctrl->SetValue(val - int(val) == 0 ? wxString::Format(_T("%i"), int(val)) : wxNumberFormatter::ToString(val, 2, wxNumberFormatter::Style_None));
	val = value(1);
	y_textctrl->SetValue(val - int(val) == 0 ? wxString::Format(_T("%i"), int(val)) : wxNumberFormatter::ToString(val, 2, wxNumberFormatter::Style_None));
}

void PointCtrl::set_internal_any_value(const boost::any &value, bool change_event)
{
    // can be coPoint and coPoints (with idx)
    assert(m_opt.type == coPoint || (m_opt.type == coPoints && m_opt_key_idx.idx >= 0));
    Vec2d pt = boost::any_cast<Vec2d>(value);
    set_vec2d_value(pt);
}

boost::any& PointCtrl::get_value()
{
	double x, y;
	if (!x_textctrl->GetValue().ToDouble(&x) ||
		!y_textctrl->GetValue().ToDouble(&y))
	{
        set_any_value(m_value.empty() ? Vec2d(0.0, 0.0) : m_value, true);
        show_error(m_parent, _L("Invalid numeric input."));
	}
	else
	if (m_opt.min > x || x > m_opt.max ||
		m_opt.min > y || y > m_opt.max)
	{
		if (m_opt.min > x) x = m_opt.min;
		if (x > m_opt.max) x = m_opt.max;
		if (m_opt.min > y) y = m_opt.min;
		if (y > m_opt.max) y = m_opt.max;
        assert(!m_disable_change_event);
        m_disable_change_event = false;
		set_vec2d_value(Vec2d(x, y));

		show_error(m_parent, _L("Input value is out of range"));
	}

	return m_value = Vec2d(x, y);
}

void StaticText::BUILD()
{
	auto size = wxSize(wxDefaultSize);
    if (m_opt.height >= 0) size.SetHeight(m_opt.height*m_em_unit);
    if (m_opt.width >= 0) size.SetWidth(m_opt.width*m_em_unit);

    const wxString legend = from_u8(m_opt.get_default_value<ConfigOptionString>()->value);
    auto temp = new wxStaticText(m_parent, wxID_ANY, legend, wxDefaultPosition, size, wxST_ELLIPSIZE_MIDDLE);
	temp->SetFont(Slic3r::GUI::wxGetApp().normal_font());
	temp->SetBackgroundStyle(wxBG_STYLE_PAINT);
    temp->SetFont(wxGetApp().bold_font());

	wxGetApp().UpdateDarkUI(temp);

	// 	// recast as a wxWindow to fit the calling convention
	window = dynamic_cast<wxWindow*>(temp);

    if (m_opt.default_value->is_enabled(m_opt_key_idx.idx)) {
        this->set_tooltip(legend);
    } else {
        this->set_tooltip(wxString("Disabled (") + legend + ")");
    }
}

void StaticText::msw_rescale()
{
    Field::msw_rescale();

    auto size = wxSize(wxDefaultSize);
    if (m_opt.height >= 0) size.SetHeight(m_opt.height*m_em_unit);
    if (m_opt.width >= 0) size.SetWidth(m_opt.width*m_em_unit);

    if (size != wxDefaultSize)
    {
        wxStaticText* field = dynamic_cast<wxStaticText*>(window);
        field->SetSize(size);
        field->SetMinSize(size);
    }
}

void SliderCtrl::BUILD()
{
	auto size = wxSize(wxDefaultSize);
	if (m_opt.height >= 0) size.SetHeight(m_opt.height);
	if (m_opt.width >= 0) size.SetWidth(m_opt.width);

	auto temp = new wxBoxSizer(wxHORIZONTAL);

	int def_val = m_opt.get_default_value<ConfigOptionInt>()->value;
	int min = m_opt.min == -FLT_MAX ? 0   : (int)m_opt.min;
	int max = m_opt.max ==  FLT_MAX ? 100 : INT_MAX;

	m_slider = new wxSlider(m_parent, wxID_ANY, def_val * m_scale,
							min * m_scale, max * m_scale,
							wxDefaultPosition, size);
	m_slider->SetFont(Slic3r::GUI::wxGetApp().normal_font());
	m_slider->SetBackgroundStyle(wxBG_STYLE_PAINT);
 	wxSize field_size(40, -1);

	m_textctrl = new wxTextCtrl(m_parent, wxID_ANY, wxString::Format("%d", m_slider->GetValue()/m_scale),
								wxDefaultPosition, field_size);
	m_textctrl->SetFont(Slic3r::GUI::wxGetApp().normal_font());
	m_textctrl->SetBackgroundStyle(wxBG_STYLE_PAINT);

	temp->Add(m_slider, 1, wxEXPAND, 0);
	temp->Add(m_textctrl, 0, wxALIGN_CENTER_VERTICAL, 0);

	m_slider->Bind(wxEVT_SLIDER, ([this](wxCommandEvent e) {
		if (!m_disable_change_event) {
			int val = boost::any_cast<int>(get_value());
			m_textctrl->SetLabel(wxString::Format("%d", val));
			on_change_field();
		}
	}), m_slider->GetId());

	m_textctrl->Bind(wxEVT_TEXT, ([this](wxCommandEvent e) {
		std::string value = e.GetString().utf8_str().data();
		if (is_matched(value, "^-?\\d+(\\.\\d*)?$")) {
			m_disable_change_event = true;
			m_slider->SetValue(stoi(value)*m_scale);
			m_disable_change_event = false;
			on_change_field();
		}
	}), m_textctrl->GetId());

	m_sizer = dynamic_cast<wxSizer*>(temp);
}

void SliderCtrl::set_internal_any_value(const boost::any &value, bool change_event)
{
    // only with ConfigOptionDef::GUIType::slider: & coFloat or coInt
    assert(m_opt.gui_type == ConfigOptionDef::GUIType::slider && (m_opt.type == coFloat || m_opt.type == coInt));
    if (m_opt.type == coFloat) {
        m_slider->SetValue(boost::any_cast<double>(value) * m_scale);
        double val = boost::any_cast<double>(get_value());
        m_textctrl->SetLabel(wxString::Format("%d", val));
    } else if (m_opt.type == coInt) {
        m_slider->SetValue(boost::any_cast<int32_t>(value) * m_scale);
        int32_t val = boost::any_cast<int32_t>(get_value());
        m_textctrl->SetLabel(wxString::Format("%d", val));
    }
}

boost::any &SliderCtrl::get_value()
{
    // 	int ret_val;
    // 	x_textctrl->GetValue().ToDouble(&val);
    if (m_opt.type == coFloat) {
        return m_value = double(m_slider->GetValue() / m_scale);
    } else if (m_opt.type == coInt) {
        return m_value = int32_t(m_slider->GetValue() / m_scale);
    }
    assert(false);
    return m_value;
}



} // Slic3r :: GUI

#ifndef slic3r_tests_plugins_portable_hexfloat_hpp_
#define slic3r_tests_plugins_portable_hexfloat_hpp_

// Golden digests hash text that contains doubles written with std::hexfloat.
// The standard leaves the hexfloat digit count to the library: MSVC writes all
// 13 fraction digits ("0x1.4000000000000p-2") while libstdc++ drops trailing
// zeros ("0x1.4p-2"). use_portable_hexfloat() makes every library write the
// MSVC form, so one set of goldens holds on Windows, Linux and macOS.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ios>
#include <locale>
#include <ostream>

namespace Slic3r { namespace Test {

// Writes finite doubles in hexfloat mode as [-]0x<lead>.<13 hex digits>p<signed exponent>;
// other values and other float fields keep the classic behaviour.
class PortableHexfloatPut : public std::num_put<char>
{
protected:
    iter_type do_put(iter_type out, std::ios_base &stream, char fill, double value) const override
    {
        const std::ios_base::fmtflags hexfloat = std::ios_base::fixed | std::ios_base::scientific;
        if ((stream.flags() & std::ios_base::floatfield) != hexfloat || !std::isfinite(value))
            return std::num_put<char>::do_put(out, stream, fill, value);
        uint64_t bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        const int biased = int((bits >> 52) & 0x7ff);
        const unsigned long long fraction = bits & ((uint64_t(1) << 52) - 1);
        // Zero has exponent 0; subnormals use the minimum normal exponent.
        const int exponent = biased != 0 ? biased - 1023 : (fraction != 0 ? -1022 : 0);
        char text[48];
        std::snprintf(text, sizeof(text), "%s0x%d.%013llxp%+d", (bits >> 63) != 0 ? "-" : "",
                      biased != 0 ? 1 : 0, fraction, exponent);
        for (const char *c = text; *c != '\0'; ++c)
            *out++ = *c;
        return out;
    }
};

// Imbue the classic locale with PortableHexfloatPut and select hexfloat output.
inline void use_portable_hexfloat(std::ostream &stream)
{
    stream.imbue(std::locale(std::locale::classic(), new PortableHexfloatPut));
    stream << std::hexfloat;
}

} } // namespace Slic3r::Test

#endif // slic3r_tests_plugins_portable_hexfloat_hpp_

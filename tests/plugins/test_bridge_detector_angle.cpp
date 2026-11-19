#include <catch2/catch.hpp>

#include "libslic3r/BridgeDetector.hpp"

/* Check the automatic bridge detector when no direction spans two anchors.
   The fixture supplies the scaled bridge outline and the slice below it.

       TEST_CASE
       `-- BridgeDetector::detect_angle(): retry with directions from the contour
*/
using namespace Slic3r;

namespace {

// Bridge region and lower slice of a sliced part (scaled coordinates): a thin U-shaped
// strip around the edge of the layer below, with no line anchored at both ends.
const Points k_bridge{
    {-40305979, -10613607}, {-40272916, -10581384}, {-40245647, -10533669}, {-40235012, -10507909},
    {-40195446, -10355447}, {-40192661, -10337706}, {-40187569, -10286133}, {-40236425, -10395181},
    {-40242043, -10399865}, {-40303204, -10423987}, {-40503211, -10423925}, {-40542979, -10415871},
    {-40633738, -10389660}, {-40650034, -10375383}, {-40757467, -10244185}, {-40761986, -10236313},
    {-40781092, -10179506}, {-40808834, -9987439}, {-40802674, 10012563}, {-40774820, 10204613},
    {-40755680, 10261408}, {-40751155, 10269278}, {-40643638, 10400407}, {-40627329, 10414678},
    {-40536555, 10440832}, {-40496784, 10448862}, {-40296779, 10448800}, {-40230020, 10417855},
    {-40217804, 10400272}, {-40181029, 10312603}, {-40185547, 10361711}, {-40226713, 10531159},
    {-40268525, 10609110}, {-40298661, 10640390}, {-40317041, 10646536}, {-40484691, 10646589},
    {-40577389, 10628605}, {-40676087, 10567699}, {-40781018, 10457197}, {-40787285, 10447608},
    {-40839355, 10334674}, {-40875332, 10225845}, {-40883249, 10179645}, {-40895923, 10007995},
    {-40902079, -9982818}, {-40889513, -10154431}, {-40881539, -10201009}, {-40845717, -10309512},
    {-40791859, -10426509}, {-40781955, -10444309}, {-40765161, -10465078}, {-40684736, -10546068},
    {-40588836, -10602662}, {-40491242, -10621658}, {-40326264, -10621710}};
const Points k_lower{
    {-40242043, -10399865}, {-40236425, -10395181}, {-40172973, -10253555}, {-40157754, -10192597},
    {-40140600, -9987640}, {-40134440, 10012352}, {-40149400, 10204426}, {-40166652, 10278327},
    {-40217804, 10400272}, {-40230020, 10417855}, {-40296779, 10448800}, {-40496784, 10448862},
    {-40536555, 10440832}, {-40627329, 10414678}, {-40643638, 10400407}, {-40751155, 10269278},
    {-40755680, 10261408}, {-40774820, 10204613}, {-40802674, 10012563}, {-40808834, -9987439},
    {-40781092, -10179506}, {-40761986, -10236313}, {-40757467, -10244185}, {-40650034, -10375383},
    {-40633738, -10389660}, {-40542979, -10415871}, {-40503211, -10423925}, {-40303204, -10423987}};

} // namespace

// Without a direction anchored at both ends, the automatic detection retries with the
// directions of the bridge contour; the automatic sentinel must not become a candidate.
TEST_CASE("Automatic bridge detection without a fully anchored direction returns a valid angle",
          "[plugins][bridge-detector][bridge-direction]")
{
    BridgeDetector detector(ExPolygon(Polygon(k_bridge)), ExPolygons{ExPolygon(Polygon(k_lower))}, 167136, 41784, 1);

    REQUIRE(detector.detect_angle());
    INFO("angle: " << detector.angle);
    CHECK(detector.angle >= 0.);
    CHECK(detector.angle < PI);
}

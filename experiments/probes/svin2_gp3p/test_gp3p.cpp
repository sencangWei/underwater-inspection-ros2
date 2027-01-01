// D06, frame 150370152000 ns. See each group for the four observation indices.
// Fail if a world-axis change, reordering the generator triplet or rounding
// the same landmarks changes the solution or breaks the three ray equations.
#include <opengv/absolute_pose/NoncentralAbsoluteAdapter.hpp>
#include <opengv/sac_problems/absolute_pose/AbsolutePoseSacProblem.hpp>
#include <algorithm>
#include <iostream>
#include "stable_gp3p.hpp"

int check(const opengv::points_t& first, const opengv::points_t& second,
          const opengv::bearingVectors_t& rays, const std::vector<int>& eye) {
  using namespace opengv;
  using Problem = sac_problems::absolute_pose::AbsolutePoseSacProblem;
  const translations_t offsets = {{.3, -.06, 0}, {.3, .06, 0}};
  rotation_t camera;
  camera << 0,0,1, 1,0,0, 0,1,0;
  const rotations_t cameras = {camera, camera};
  // Propagated orientation from D06 replay C, before the solve. No truth input.
  const rotation_t prior = Eigen::Quaterniond(-.0004734809542197, .9999951961749,
      .00007056416373497, .003062427719734).normalized().toRotationMatrix();
  int count = 0, invalid = 0;
  double maxRay = 0, maxDelta = 0, maxRotation = 0;
  transformation_t reference;
  for (int yaw = 0; yaw < 360; yaw += 15) {
    const rotation_t world = Eigen::AngleAxisd(yaw * std::acos(-1.) / 180.,
                                              point_t::UnitZ()).toRotationMatrix();
    if (!world.isUnitary(1e-12) || world.determinant() < 0) return 2;
    for (int mask = 0; mask < 16; ++mask) {
      points_t points;
      for (int i = 0; i < 4; ++i)
        points.push_back(world * ((mask & (1 << i)) ? second[i] : first[i]));
      absolute_pose::NoncentralAbsoluteAdapter a(rays, eye, points, offsets, cameras);
      b0::gp3p::Stable<Problem> model(a, world * prior);
      std::vector<int> idx = {0, 1, 2, 3};
      do {
        transformation_t pose;
        if (!model.computeModelCoefficients(idx, pose) || !pose.allFinite()) {
          ++invalid;
          continue;
        }
        for (int i = 0; i < 3; ++i) {
          const point_t v = pose.leftCols<3>().transpose() * (points[i] - pose.col(3))
                            - offsets[eye[i]];
          maxRay = std::max(maxRay, (v.normalized() - camera * rays[i]).norm());
        }
        pose = world.transpose() * pose;
        if (!count++) reference = pose;
        maxDelta = std::max(maxDelta, (pose.col(3) - reference.col(3)).norm());
        maxRotation = std::max(maxRotation, (pose.leftCols<3>() - reference.leftCols<3>()).norm());
      } while (std::next_permutation(idx.begin(), idx.begin()+3));
    }
  }
  std::cout << "valid " << count << " failed " << invalid << " max ray " << maxRay
            << " max translation (m) " << maxDelta << " max rotation matrix delta "
            << maxRotation << '\n';
  return (invalid || count != 2304 || maxRay > 1.e-6 || maxDelta > 1.e-5 || maxRotation > 1.e-5);
}

int main() {
  int failures = 0;
  // [17, 372, 317, 130]
  failures += check(
      {{5.5283726649697726, -2.2415697827421361, -0.89693862556138881},
       {3.2467306259190645, -0.45433416301129698, -0.62085819122659858},
       {3.1663190708819191, 0.2426356563536968, -0.72677371197487661},
       {5.5219075716055634, -2.6248152135451344, -0.27011028402315584}},
      {{5.5283726649815019, -2.2415697827405276, -0.8969386255030487},
       {3.2467306259328432, -0.45433416301171298, -0.62085819119301144},
       {3.1663190708968645, 0.24263565635332499, -0.72677371194238582},
       {5.521907571615686, -2.6248152135455802, -0.27011028396575676}},
      {{0.40015884832003457, 0.13157396914870698, 0.90695159008275561},
       {0.13068574761298779, 0.15816559458957596, 0.97872615171914157},
       {-0.10191312899456303, 0.200728360223627, 0.97433148339796105},
       {0.45770188949931723, 0.023889818027547801, 0.88878470786988983}},
      {0, 1, 1, 0});
  // [100, 331, 345, 375]
  failures += check(
      {{3.0714621487538714, 0.20036586918850741, -1.1709060541951792},
       {3.3860997162472892, 0.54222363785708949, -0.5117095621459582},
       {3.2338876138661372, 0.44687857341211418, -0.063108130748641952},
       {3.0888611955285565, 0.050212823052328028, -1.1018111262786767}},
      {{3.0714621487735441, 0.20036586918816141, -1.1709060541637011},
       {3.3860997163055173, 0.54222363786562433, -0.51170956211682295},
       {3.2338876138805674, 0.44687857341361636, -0.063108130714708333},
       {3.0888611955456744, 0.050212823052189597, -1.1018111262463854}},
      {{-0.047111642126210149, 0.34997219865184676, 0.93557466476330164},
       {-0.19053082545666969, 0.11833644046189579, 0.97452269927878465},
       {-0.1700688105324269, -0.02716376834892929, 0.98505772895458843},
       {-0.038503265334817488, 0.32614530636551281, 0.94453519664134389}},
      {0, 1, 1, 1});
  // [90, 331, 126, 183]
  failures += check(
      {{3.190893415946479, -0.14850651286651001, 0.03752104093288134},
       {3.3860997162472892, 0.54222363785708949, -0.5117095621459582},
       {3.19084448219711, 0.4066430986883503, -1.0447912193560154},
       {3.2381754457430563, -0.51552833770513318, 0.083829579326077416}},
      {{3.1908934159608333, -0.14850651286721192, 0.037521040966366298},
       {3.3860997163055173, 0.54222363786562433, -0.51170956211682295},
       {3.1908444821921873, 0.40664309868558884, -1.0447912193157984},
       {3.2381754459129453, -0.51552833773675022, 0.083829579371725388}},
      {{0.071613162776654971, -0.062064741073100969, 0.99549963477273729},
       {-0.19053082545666969, 0.11833644046189579, 0.97452269927878465},
       {-0.11364317640398515, 0.29774512217844101, 0.94785709401563167},
       {0.19016086619642342, -0.072777615457890424, 0.97905171653783907}},
      {0, 1, 0, 0});
  return failures != 0;
}

#include <gtest/gtest.h>
#include <WebARKitManager.h>
#include <WebARKitTrackers/WebARKitOpticalTracking/WebARKitEnums.h>
#include <WebARKitTrackers/WebARKitOpticalTracking/WebARKitUtils.h>
#include <WebARKitCamera.h>
#include <WebARKitTrackers/WebARKitOpticalTracking/WebARKitConfig.h>
#include <WebARKitPattern.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>

class WebARKitEnumTest : public testing::TestWithParam<std::tuple<webarkit::TRACKER_TYPE, webarkit::ColorSpace>> {};


TEST_P(WebARKitEnumTest, TestEnumValues) {
  webarkit::TRACKER_TYPE tracker_value = std::get<0>(GetParam());
  webarkit::ColorSpace color_value = std::get<1>(GetParam());
  EXPECT_TRUE(tracker_value == webarkit::TRACKER_TYPE::AKAZE_TRACKER ||
              tracker_value == webarkit::TRACKER_TYPE::ORB_TRACKER ||
              tracker_value == webarkit::TRACKER_TYPE::FREAK_TRACKER ||
              tracker_value == webarkit::TRACKER_TYPE::TEBLID_TRACKER);
  EXPECT_TRUE(color_value == webarkit::ColorSpace::RGB ||
              color_value == webarkit::ColorSpace::RGBA ||
              color_value == webarkit::ColorSpace::GRAY ||
              color_value == webarkit::ColorSpace::BGR ||
              color_value == webarkit::ColorSpace::BGRA);
}

INSTANTIATE_TEST_SUITE_P(WebARKitEnumTestSuite, WebARKitEnumTest,
                         testing::Combine(testing::ValuesIn({webarkit::TRACKER_TYPE::AKAZE_TRACKER,
                                                             webarkit::TRACKER_TYPE::ORB_TRACKER,
                                                             webarkit::TRACKER_TYPE::FREAK_TRACKER,
                                                             webarkit::TRACKER_TYPE::TEBLID_TRACKER}),
                                          testing::ValuesIn({webarkit::ColorSpace::RGB,
                                                             webarkit::ColorSpace::RGBA,
                                                             webarkit::ColorSpace::GRAY,
                                                             webarkit::ColorSpace::BGR,
                                                             webarkit::ColorSpace::BGRA})));

// WebARKitLib#25: the enum values are part of the JS/C ABI, so new entries must be
// appended rather than renumbering the existing ones.
TEST(WebARKitEnumTest, ColorSpaceValuesAreStable) {
  EXPECT_EQ(webarkit::ColorSpace::RGB, 0);
  EXPECT_EQ(webarkit::ColorSpace::RGBA, 1);
  EXPECT_EQ(webarkit::ColorSpace::GRAY, 2);
  EXPECT_EQ(webarkit::ColorSpace::BGR, 3);
  EXPECT_EQ(webarkit::ColorSpace::BGRA, 4);
}

// WebARKitLib#25: the same picture handed over in RGB(A) or BGR(A) order must give
// the same grayscale image, for both convert2Grayscale overloads.
TEST(WebARKitColorSpaceTest, BgrAndRgbOrdersGiveSameGray) {
  // Distinct R/G/B values per pixel so a channel swap would change the luma.
  cv::Mat rgb(4, 4, CV_8UC3);
  cv::randu(rgb, cv::Scalar::all(0), cv::Scalar::all(255));
  cv::Mat bgr, rgba, bgra;
  cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
  cv::cvtColor(rgb, rgba, cv::COLOR_RGB2RGBA);
  cv::cvtColor(rgb, bgra, cv::COLOR_RGB2BGRA);

  cv::Mat expected = webarkit::convert2Grayscale(rgb, rgb.cols, rgb.rows, webarkit::ColorSpace::RGB);

  auto expectSame = [&](cv::Mat gray) {
    ASSERT_EQ(gray.type(), CV_8UC1);
    EXPECT_EQ(cv::norm(gray, expected, cv::NORM_INF), 0.0);
  };
  expectSame(webarkit::convert2Grayscale(bgr, bgr.cols, bgr.rows, webarkit::ColorSpace::BGR));
  expectSame(webarkit::convert2Grayscale(rgba, rgba.cols, rgba.rows, webarkit::ColorSpace::RGBA));
  expectSame(webarkit::convert2Grayscale(bgra, bgra.cols, bgra.rows, webarkit::ColorSpace::BGRA));
  expectSame(webarkit::convert2Grayscale(bgr.data, bgr.cols, bgr.rows, webarkit::ColorSpace::BGR).clone());
  expectSame(webarkit::convert2Grayscale(bgra.data, bgra.cols, bgra.rows, webarkit::ColorSpace::BGRA).clone());
}
                                                          
TEST(WebARKitConfigTest, TestConfigValues) {
  EXPECT_DOUBLE_EQ(DEFAULT_NN_MATCH_RATIO, 0.7);
  EXPECT_DOUBLE_EQ(TEBLID_NN_MATCH_RATIO, 0.8);
  EXPECT_DOUBLE_EQ(AKAZE_NN_MATCH_RATIO, 0.8);
  EXPECT_DOUBLE_EQ(FREAK_NN_MATCH_RATIO, 0.8);
  EXPECT_EQ(DEFAULT_MAX_FEATURES, 800);
  EXPECT_EQ(TEBLID_MAX_FEATURES, 1000);
  EXPECT_EQ(N, 10);
  EXPECT_EQ(MIN_NUM_MATCHES, 8);
  EXPECT_EQ(maxLevel, 3);
  EXPECT_EQ(featureDetectPyramidLevel, 1.05f);
  EXPECT_EQ(featureBorder, 8);
  EXPECT_EQ(WEBARKIT_HEADER_VERSION_STRING, "0.13.0");
}

TEST(WebARKitConfigTest, TestWinSize) {
  cv::Size expected_size(31, 31);
  EXPECT_EQ(expected_size.width, winSize.width);
  EXPECT_EQ(expected_size.height, winSize.height);
}

TEST(WebARKitConfigTest, TestTermCriteria) {
  int expected_type = cv::TermCriteria::COUNT | cv::TermCriteria::EPS;
  int expected_max_count = 20;
  double expected_epsilon = 0.03;
  EXPECT_EQ(expected_type, termcrit.type);
  EXPECT_EQ(expected_max_count, termcrit.maxCount);
  EXPECT_EQ(expected_epsilon, termcrit.epsilon);
}

TEST(WebARKitConfigTest, TestBlurSize) {
  cv::Size expected_blur_size(3, 3);
  EXPECT_EQ(expected_blur_size.width, blurSize.width);
  EXPECT_EQ(expected_blur_size.height, blurSize.height);
}

TEST(WebARKitConfigTest, TestPIConstant) {
  double internal_m_pi = 3.14159265358979323846;
  EXPECT_EQ(internal_m_pi, m_pi);
}

TEST(WebARKitCameraTest, TestCamera) {
  int width = 640;
  int height = 480;
  webarkit::WebARKitCamera camera;
  EXPECT_TRUE(camera.setupCamera(width, height));
  std::array<double, 9> camera_mat = camera.getCameraData();
  EXPECT_EQ(camera_mat[0], 571.25920269684582);
  EXPECT_EQ(camera_mat[2], 320.0);
  EXPECT_EQ(camera_mat[4], 571.25920269684582);
  EXPECT_EQ(camera_mat[5], 240.0);
  EXPECT_EQ(camera_mat[8], 1.0);
  EXPECT_EQ(camera.getFocalLength(), 571.25920269684582);
  camera.printSettings();
}

TEST(WebARKitGLTest, TestCameraProjectionMatrix) {
  int width = 640;
  int height = 480;
  webarkit::WebARKitCamera camera;
  camera.setupCamera(width, height);
  std::array<double, 9> camera_mat = camera.getCameraData();
  std::array<double, 16> projectionMatrix = {0.0};
  webarkit::cameraProjectionMatrix(camera_mat, 0.01, 100.0, width, height, projectionMatrix);
  EXPECT_EQ(projectionMatrix[0], 1.7851850084276433);
  EXPECT_EQ(projectionMatrix[5], 2.3802466779035241);
  EXPECT_EQ(projectionMatrix[10], -1.0002000200020003);
  EXPECT_EQ(projectionMatrix[11], -1.0);
  EXPECT_EQ(projectionMatrix[14], -0.020002000200020003);
}

// Check WebARKitManager initialisation.
TEST(WebARKitTest, InitialiseBaseAkazeTest) {
  // Create a WebARKitManager object
  webarkit::WebARKitManager manager;
  // Check if the WebARKitManager initialisation is successful
  EXPECT_TRUE(manager.initialiseBase(webarkit::TRACKER_TYPE::AKAZE_TRACKER, 640, 480));
}

// Check WebARKitManager initialisation.
TEST(WebARKitTest, InitialiseBaseFreakTest) {
  // Create a WebARKitManager object
  webarkit::WebARKitManager manager;
  // Check if the WebARKitManager initialisation is successful
  EXPECT_TRUE(manager.initialiseBase(webarkit::TRACKER_TYPE::FREAK_TRACKER, 640, 480));
}

// Check WebARKitManager initialisation.
TEST(WebARKitTest, InitialiseBaseOrbTest) {
  // Create a WebARKitManager object
  webarkit::WebARKitManager manager;
  // Check if the WebARKitManager initialisation is successful
  EXPECT_TRUE(manager.initialiseBase(webarkit::TRACKER_TYPE::ORB_TRACKER, 640, 480));
}

// Check WebARKitManager initialisation.
TEST(WebARKitTest, InitialiseBaseTeblidTest) {
  // Create a WebARKitManager object
  webarkit::WebARKitManager manager;
  // Check if the WebARKitManager initialisation is successful
  EXPECT_TRUE(manager.initialiseBase(webarkit::TRACKER_TYPE::TEBLID_TRACKER, 640, 480));
}

// Check WebARKit version
TEST(WebARKitTest, CheckWebARKitVersion) {
  // Create a WebARKitManager object
  webarkit::WebARKitManager manager;
  // Init the manager with the Akaze tracker
  manager.initialiseBase(webarkit::TRACKER_TYPE::AKAZE_TRACKER, 640, 480);
  // Check if the WebARKit version is correct
  EXPECT_STREQ(manager.getWebARKitVersion().c_str(), "0.13.0");
}

// Check cameraProjectionMatrix from manager
TEST(WebARKitTest, CheckCameraProjectionMatrix) {
  // Create a WebARKitManager object
  webarkit::WebARKitManager manager;
  // Init the manager with the Akaze tracker
  manager.initialiseBase(webarkit::TRACKER_TYPE::AKAZE_TRACKER, 640, 480);
  // Check if the cameraProjectionMatrix is correct
  std::array<double, 16> camProjectionMatrix = manager.getCameraProjectionMatrix();
  EXPECT_EQ(camProjectionMatrix[0], 1.7851850084276433);
  EXPECT_EQ(camProjectionMatrix[5], 2.3802466779035241);
  EXPECT_EQ(camProjectionMatrix[10], -1.0002000200020003);
  EXPECT_EQ(camProjectionMatrix[11], -1.0);
  EXPECT_EQ(camProjectionMatrix[14], -0.20002000200020004);
}

TEST(WebARKitTest, InitTrackerTest) {
  // Create a WebARKitManager object
  webarkit::WebARKitManager manager;
  // Init the manager with the Akaze tracker
  manager.initialiseBase(webarkit::TRACKER_TYPE::AKAZE_TRACKER, 640, 480);
  // Load the test image
  cv::Mat image = cv::imread("../pinball.jpg", cv::IMREAD_GRAYSCALE);

  if(image.data == NULL) {
    std::cout << "Something wrong while reading the image!" << std::endl;
  }
  
  if(image.empty()) {
    image = cv::Mat::zeros(2048, 1637,  CV_8UC4);
  }

  ASSERT_FALSE(image.empty());

  int width = image.cols;
  int height = image.rows;
  unsigned char* data = image.data;
  EXPECT_EQ(image.cols, 1637);
  EXPECT_EQ(image.rows, 2048);
  // Check if initTracker returns sucessfully
  EXPECT_TRUE(manager.initTracker(data, width, height, webarkit::ColorSpace::GRAY));
}

TEST(WebARKitTest, InitTrackerTest2) {
  // Create a WebARKitManager object
  webarkit::WebARKitManager manager;
  // Init the manager with the Akaze tracker
  manager.initialiseBase(webarkit::TRACKER_TYPE::AKAZE_TRACKER, 640, 480);
  // Load the test image
  cv::Mat image = cv::imread("../pinball.jpg", cv::IMREAD_GRAYSCALE);

  if(image.data == NULL) {
    std::cout << "Something wrong while reading the image!" << std::endl;
  }

  if(image.empty()) {
    image = cv::Mat::zeros(2048, 1637,  CV_8UC4);
  }

  ASSERT_FALSE(image.empty());

  int width = image.cols;
  int height = image.rows;
  //unsigned char* data = image.data;
  EXPECT_EQ(image.cols, 1637);
  EXPECT_EQ(image.rows, 2048);
  // Check if initTracker returns sucessfully
  EXPECT_TRUE(manager.initTracker(image, width, height, webarkit::ColorSpace::GRAY));
}

// WebARKitLib#25: cv::imread decodes to BGR, so a native caller can now hand the
// reference image straight to initTracker without converting it first.
TEST(WebARKitTest, InitTrackerBGRTest) {
  webarkit::WebARKitManager manager;
  manager.initialiseBase(webarkit::TRACKER_TYPE::AKAZE_TRACKER, 640, 480);
  cv::Mat image = cv::imread("../pinball.jpg", cv::IMREAD_COLOR);
  ASSERT_FALSE(image.empty());
  ASSERT_EQ(image.type(), CV_8UC3);
  EXPECT_TRUE(manager.initTracker(image.data, image.cols, image.rows, webarkit::ColorSpace::BGR));
}


// Check WebARKit version
TEST(WebARKitTest, CheckShutDown) {
  // Create a WebARKitManager object
  webarkit::WebARKitManager manager;
  // Init the manager with the Akaze tracker
  manager.initialiseBase(webarkit::TRACKER_TYPE::AKAZE_TRACKER, 640, 480);
  // Check if the WebARKit went down successfully
  EXPECT_TRUE(manager.shutdown());
}

// WebARKitLib#91: a frame larger than featureImageMinSize (640x480) is detected on a pyrDown'd
// copy, and a frame that copy did not detect is retried at full resolution (#53). With no
// marker in view that retry used to run on every frame, doubling the cost of searching.
namespace {

// 1280x960 is downsampled once, so the full-resolution retry exists.
constexpr int kBigW = 1280;
constexpr int kBigH = 960;

// A deterministic texture with no marker in it: it has features, but nothing that matches.
cv::Mat noFrame() {
  cv::RNG rng(12345);
  cv::Mat m(kBigH, kBigW, CV_8UC1);
  rng.fill(m, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(m, m, cv::Size(5, 5), 0);
  return m;
}

// The pinball reference scaled by `scale` and pasted in the middle of a mid-grey frame. At 0.15
// the downsampled pass finds 14 matches, one below the floor of 15 for AKAZE, while the
// full-resolution pass finds 76: the small marker of #53.
cv::Mat frameWithMarker(const cv::Mat &reference, double scale) {
  cv::Mat frame(kBigH, kBigW, CV_8UC1, cv::Scalar(128));
  cv::Mat small;
  cv::resize(reference, small, cv::Size(), scale, scale, cv::INTER_AREA);
  small.copyTo(frame(cv::Rect((kBigW - small.cols) / 2, (kBigH - small.rows) / 2, small.cols, small.rows)));
  return frame;
}

struct BigFrameTracker {
  webarkit::WebARKitManager manager;
  cv::Mat reference;

  BigFrameTracker() {
    // Every detection draws from the library's global generator; start each test from the same
    // state so that what ran before it in the process cannot change which points are tracked.
    rng = cv::RNG(0xFFFFFFFF);
    reference = cv::imread("../pinball.jpg", cv::IMREAD_GRAYSCALE);
    manager.initialiseBase(webarkit::TRACKER_TYPE::AKAZE_TRACKER, kBigW, kBigH);
    if (!reference.empty()) {
      manager.initTracker(reference, reference.cols, reference.rows, webarkit::ColorSpace::GRAY);
    }
  }

  void feed(const cv::Mat &frame) {
    manager.processFrameData(frame.data, frame.cols, frame.rows, webarkit::ColorSpace::GRAY,
                             webarkit::BLUR_TYPE::NONE_BLUR);
  }
  int retries() { return manager.getTracker()->getFullResRetryCount(); }
};

}  // namespace

TEST(WebARKitFullResRetryTest, FramesWithNoMarkerDoNotRetryEveryTime) {
  BigFrameTracker t;
  ASSERT_FALSE(t.reference.empty());
  const cv::Mat frame = noFrame();
  for (int i = 0; i < 6; i++) t.feed(frame);
  EXPECT_FALSE(t.manager.isValid());
  // Once at the start and then every third frame (frames 0 and 3), not on all six.
  EXPECT_EQ(t.retries(), 2);
}

// The small marker of #53 must still be found: the pyramid pass fails, the full-resolution
// retry detects it, and optical flow then holds it.
TEST(WebARKitFullResRetryTest, ASmallMarkerIsStillFoundAtFullResolution) {
  BigFrameTracker t;
  ASSERT_FALSE(t.reference.empty());
  const cv::Mat frame = frameWithMarker(t.reference, 0.15);
  for (int i = 0; i < 3; i++) t.feed(frame);
  EXPECT_TRUE(t.manager.isValid());
  EXPECT_GE(t.retries(), 1);  // it was the full-resolution pass that found it
}

// A pyramid pass that came close (here 14 matches against a floor of 15) is a signal that a
// marker is there: the retry runs at once, however many empty frames came before it.
TEST(WebARKitFullResRetryTest, ASignalOnThePyramidPassRetriesAtOnce) {
  BigFrameTracker t;
  ASSERT_FALSE(t.reference.empty());
  const cv::Mat empty = noFrame();
  const cv::Mat withMarker = frameWithMarker(t.reference, 0.15);
  t.feed(empty);       // the retry of the first empty frame; the next two are skipped
  t.feed(withMarker);  // the pyramid pass has a signal, so the retry is not skipped
  t.feed(withMarker);
  EXPECT_TRUE(t.manager.isValid());
  // One retry for the empty frame and one for each marker frame: a cadence alone would skip
  // the marker frames and find nothing.
  EXPECT_EQ(t.retries(), 3);
}

// The smallest marker the full-resolution pass still finds (0.12): the downsampled pass has 3
// matches, no signal, so only the retry detects it. Detecting it must restart the cadence, or
// the next frame skips its retry and the marker is found two frames late. Before the cadence
// it was valid after four frames; it must not take longer.
TEST(WebARKitFullResRetryTest, AMarkerOnlyTheRetryFindsIsNotFoundLater) {
  BigFrameTracker t;
  ASSERT_FALSE(t.reference.empty());
  const cv::Mat frame = frameWithMarker(t.reference, 0.12);
  for (int i = 0; i < 4; i++) t.feed(frame);
  EXPECT_TRUE(t.manager.isValid());
}

// The cadence belongs to a target: a new reference image restarts it. Two empty frames leave the
// counter at 2 (the next retry would be a frame away), and loading a target must not inherit that.
TEST(WebARKitFullResRetryTest, ANewTargetRestartsTheCadence) {
  BigFrameTracker t;
  ASSERT_FALSE(t.reference.empty());
  const cv::Mat empty = noFrame();
  t.feed(empty);  // retries, the counter moves on
  t.feed(empty);  // skipped
  ASSERT_EQ(t.retries(), 1);

  t.manager.initTracker(t.reference, t.reference.cols, t.reference.rows, webarkit::ColorSpace::GRAY);
  t.feed(frameWithMarker(t.reference, 0.12));  // no pyramid signal: only the cadence decides
  EXPECT_EQ(t.retries(), 2);  // retried at once; without the reset it would still be 1
}

// WebARKitLib#133: the pose that WebARKitPatternTrackingInfo::cameraPoseFromPoints returns, on
// input built the way the optical tracker builds it: planar reference points (z = 0, in reference
// pixels) warped through a homography (TrackingPointSelector::GetTrackedFeaturesWarped). The pose is
// compared with the true pose; the cases are drawn from a cv::RNG with a fixed seed, so every run is
// the same.
namespace {

const cv::Matx33d kPoseK(800, 0, 320, 0, 800, 240, 0, 0, 1);
constexpr float kRefW = 640.0f;
constexpr float kRefH = 480.0f;
constexpr double kNoisePx = 0.7;
constexpr double kDeg = 3.14159265358979323846 / 180.0;

cv::Matx33d rotX(double a) { return cv::Matx33d(1, 0, 0, 0, std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a)); }
cv::Matx33d rotZ(double a) { return cv::Matx33d(std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a), 0, 0, 0, 1); }

struct PoseError {
  double rotDeg;    // angle of R * R_true^T
  double transRel;  // |t - t_true| / |t_true|
};

// The true pose of one case: the centre of the kRefW x kRefH reference at `distance` in front of the
// camera, where it projects within +-40 px of the principal point on each axis, turned by a random
// angle in its own plane and then tilted by `tiltDeg` about the camera x axis, with a random sign.
// Every random draw is a statement of its own, so the order of the draws, and so the cases, do not
// depend on the compiler's order of evaluating function arguments.
struct Scene {
  cv::Matx33d R;
  cv::Vec3d t;
};

Scene randomScene(cv::RNG &rng, double distance, double tiltDeg) {
  const double sign = rng.uniform(0, 2) == 0 ? -1.0 : 1.0;
  const double roll = rng.uniform(-180.0, 180.0) * kDeg;
  const double offsetX = rng.uniform(-40.0, 40.0);
  const double offsetY = rng.uniform(-40.0, 40.0);
  Scene s;
  s.R = rotX(sign * tiltDeg * kDeg) * rotZ(roll);
  const cv::Vec3d centre(offsetX * distance / kPoseK(0, 0), offsetY * distance / kPoseK(1, 1), distance);
  s.t = centre - s.R * cv::Vec3d(kRefW / 2, kRefH / 2, 0);
  return s;
}

// n random reference points and their projections, with Gaussian noise of kNoisePx.
void noisyMatches(cv::RNG &rng, const Scene &s, int n, std::vector<cv::Point2f> &ref, std::vector<cv::Point2f> &seen) {
  for (int i = 0; i < n; i++) {
    const float px = rng.uniform(0.0f, kRefW);
    const float py = rng.uniform(0.0f, kRefH);
    const double noiseX = rng.gaussian(kNoisePx);
    const double noiseY = rng.gaussian(kNoisePx);
    const cv::Vec3d x = kPoseK * (s.R * cv::Vec3d(px, py, 0) + s.t);
    ref.emplace_back(px, py);
    seen.emplace_back(static_cast<float>(x[0] / x[2] + noiseX), static_cast<float>(x[1] / x[2] + noiseY));
  }
}

// Warps `selected` through H, solves the pose and compares it with the scene. `originShift` is
// subtracted from the object points, as the tracker's _centerOrigin does.
PoseError solvedPoseError(const Scene &s, const std::vector<cv::Point2f> &selected, const cv::Mat &H,
                          cv::Point2f originShift) {
  std::vector<cv::Point2f> imgPts;
  std::vector<cv::Point3f> objPts;
  for (const cv::Point2f &p : selected) objPts.emplace_back(p.x - originShift.x, p.y - originShift.y, 0.0f);
  cv::perspectiveTransform(selected, imgPts, H);

  WebARKitPatternTrackingInfo info;
  cv::Mat pose;
  info.cameraPoseFromPoints(pose, objPts, imgPts, cv::Matx33f(kPoseK), cv::Mat::zeros(4, 1, CV_64FC1));

  cv::Matx33d Rest;
  cv::Vec3d test;
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) Rest(r, c) = info.pose3d.at<double>(r, c);
    test[r] = info.pose3d.at<double>(r, 3);
  }
  // Moving the object origin by o moves the translation by R * o; the rotation stays.
  const cv::Vec3d tTrue = s.t + s.R * cv::Vec3d(originShift.x, originShift.y, 0);
  const cv::Matx33d dR = Rest * s.R.t();
  const double c = std::max(-1.0, std::min(1.0, (cv::trace(dR) - 1.0) / 2.0));
  return {std::acos(c) / kDeg, cv::norm(test - tTrue) / cv::norm(tTrue)};
}

// Many points: H fitted to 100 noisy matches (as on a detection frame), then nPoints of those
// reference points warped through it.
bool manyMatchesCase(cv::RNG &rng, double distance, double tiltDeg, int nPoints, cv::Point2f originShift,
                     PoseError &e) {
  const Scene s = randomScene(rng, distance, tiltDeg);
  std::vector<cv::Point2f> ref, seen;
  noisyMatches(rng, s, 100, ref, seen);
  const cv::Mat H = cv::findHomography(ref, seen, cv::RANSAC, 3);

  std::vector<int> idx(ref.size());
  for (int i = 0; i < static_cast<int>(idx.size()); i++) idx[i] = i;
  for (int i = static_cast<int>(idx.size()) - 1; i > 0; i--) std::swap(idx[i], idx[rng.uniform(0, i + 1)]);
  std::vector<cv::Point2f> selected;
  for (int i = 0; i < nPoints; i++) selected.push_back(ref[idx[i]]);
  e = solvedPoseError(s, selected, H, originShift);
  return true;
}

// The tracking path: H fitted on the tracked points themselves with RANSAC at ransac_thresh, as
// updateTrackableHomography -> getHomographyInliers does, then those same points warped through it.
// The tracker accepts H only with more than 4 inliers, so a case with an empty H or an outlier is
// skipped. getHomographyInliers' other checks on H (determinant, scale, perspective) are not applied.
bool trackedPointsCase(cv::RNG &rng, double distance, double tiltDeg, int nPoints, PoseError &e) {
  const Scene s = randomScene(rng, distance, tiltDeg);
  std::vector<cv::Point2f> ref, seen;
  noisyMatches(rng, s, nPoints, ref, seen);
  cv::Mat inliers;
  const cv::Mat H = cv::findHomography(ref, seen, cv::RANSAC, ransac_thresh, inliers);
  if (H.empty() || cv::countNonZero(inliers) < nPoints) return false;
  e = solvedPoseError(s, ref, H, cv::Point2f(0, 0));
  return true;
}

struct PoseStats {
  double rotMedian, rotP95, shareOver5, transMedian, transP95;
  int skipped;
};

double percentile(std::vector<double> v, double q) {
  if (v.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(v.begin(), v.end());
  const size_t k = static_cast<size_t>(std::ceil(q * v.size()));  // nearest rank
  return v[std::min(v.size() - 1, k == 0 ? 0 : k - 1)];
}

// Runs `cases` cases from `seed`; the shares are over the cases that were not skipped.
PoseStats poseStats(const char *name, uint64 seed, int cases, const std::function<bool(cv::RNG &, PoseError &)> &one) {
  cv::RNG rng(seed);
  std::vector<double> rot, trans;
  int over5 = 0, skipped = 0;
  for (int i = 0; i < cases; i++) {
    PoseError e;
    if (!one(rng, e)) {
      skipped++;
      continue;
    }
    rot.push_back(e.rotDeg);
    trans.push_back(e.transRel);
    if (e.rotDeg > 5.0) over5++;
  }
  const double share = rot.empty() ? std::numeric_limits<double>::quiet_NaN() : double(over5) / rot.size();
  const PoseStats s{percentile(rot, 0.5),   percentile(rot, 0.95),  share,
                    percentile(trans, 0.5), percentile(trans, 0.95), skipped};
  std::cout << "[ POSE     ] " << name << ": cases=" << cases << " skipped=" << skipped
            << " rotation median=" << s.rotMedian << " deg p95=" << s.rotP95
            << " deg share>5deg=" << 100.0 * s.shareOver5 << "% (" << over5 << "/" << rot.size()
            << ") translation median=" << s.transMedian << " p95=" << s.transP95 << std::endl;
  return s;
}

std::function<bool(cv::RNG &, PoseError &)> manyMatches(double distance, double tiltDeg, int nPoints,
                                                       cv::Point2f originShift = cv::Point2f(0, 0)) {
  return [=](cv::RNG &rng, PoseError &e) { return manyMatchesCase(rng, distance, tiltDeg, nPoints, originShift, e); };
}

// ManyPointsMatchTheTruePose: solvePnPRansac at 363a33b, measured on these seeds.
constexpr double kNearRotMedian = 0.2571, kNearRotP95 = 0.4689, kNearTransMedian = 0.001034, kNearTransP95 = 0.004527;
constexpr double kFarRotMedian = 3.182, kFarRotP95 = 5.836, kFarTransMedian = 0.006177, kFarTransP95 = 0.01614;

}  // namespace

// Regression guard, not a failing-first test: it passes with solvePnPRansac (before #133) and with
// plain solvePnP (after), which give the same pose when no point is an outlier. It pins the
// convention of pose3d (raw OpenCV, object to camera) and its accuracy, with 60 points, the
// distance 1000 / 25 degrees tilt and 4000 / 10 degrees. The bounds are the values measured with
// solvePnPRansac at 363a33b times 1.5.
TEST(WebARKitPoseTest, ManyPointsMatchTheTruePose) {
  const PoseStats nearScene = poseStats("60 points, 1000 / 25 deg", 133001, 100, manyMatches(1000, 25, 60));
  EXPECT_LT(nearScene.rotMedian, 1.5 * kNearRotMedian);
  EXPECT_LT(nearScene.rotP95, 1.5 * kNearRotP95);
  EXPECT_LT(nearScene.transMedian, 1.5 * kNearTransMedian);
  EXPECT_LT(nearScene.transP95, 1.5 * kNearTransP95);

  const PoseStats farScene = poseStats("60 points, 4000 / 10 deg", 133002, 100, manyMatches(4000, 10, 60));
  EXPECT_LT(farScene.rotMedian, 1.5 * kFarRotMedian);
  EXPECT_LT(farScene.rotP95, 1.5 * kFarRotP95);
  EXPECT_LT(farScene.transMedian, 1.5 * kFarTransMedian);
  EXPECT_LT(farScene.transP95, 1.5 * kFarTransP95);
}

// When optical flow keeps only a few points, the tracker fits H on those points and solves the pose
// from the same points warped through it: 5 points, the fewest it accepts. solvePnPRansac then runs
// its minimal-sample path and often returns a wrong pose; plain solvePnP uses all 5 points.
TEST(WebARKitPoseTest, FewTrackedPointsGiveTheRightPose) {
  const PoseStats s = poseStats("5 tracked points, 1000 / 25 deg", 133005, 200, [](cv::RNG &rng, PoseError &e) {
    return trackedPointsCase(rng, 1000, 25, 5, e);
  });
  // Most cases must be usable, or the share below says little.
  EXPECT_LT(s.skipped, 100);
  // Share of cases more than 5 degrees off, measured on exactly this input (seed 133005, 175 cases
  // after 25 skipped) with OpenCV 4.12.0: solvePnPRansac 25.1 %, solvePnP ITERATIVE 1.1 %. The bound
  // is halfway between the two, rounded to the nearest whole percent: 13 %.
  EXPECT_LE(s.shareOver5, 0.13);
}

// The tracker's _centerOrigin (#38) subtracts half the reference size from the object points. That
// must only move the translation by R * (w/2, h/2, 0): the same cases, with and without the shift,
// give the same rotation errors, and the translation still matches its own true value.
TEST(WebARKitPoseTest, CenteredOriginOnlyMovesTheTranslation) {
  const PoseStats raw = poseStats("top-left origin", 133004, 50, manyMatches(1000, 25, 60));
  const PoseStats centred =
      poseStats("centred origin", 133004, 50, manyMatches(1000, 25, 60, cv::Point2f(kRefW / 2, kRefH / 2)));
  EXPECT_NEAR(centred.rotMedian, raw.rotMedian, 0.01);
  EXPECT_NEAR(centred.rotP95, raw.rotP95, 0.01);
  EXPECT_LT(centred.transMedian, 0.01);
  EXPECT_LT(centred.transP95, 0.05);
}

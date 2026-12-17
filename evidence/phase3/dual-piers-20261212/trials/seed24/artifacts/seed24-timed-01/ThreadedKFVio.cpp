/*********************************************************************************
 *  OKVIS - Open Keyframe-based Visual-Inertial SLAM
 *  Copyright (c) 2015, Autonomous Systems Lab / ETH Zurich
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions are met:
 *
 *   * Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *   * Neither the name of Autonomous Systems Lab / ETH Zurich nor the names of
 *     its contributors may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 *  AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 *  IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 *  ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 *  LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 *  CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 *  SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 *  INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 *  CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 *  ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *  Created on: Aug 21, 2014
 *      Author: Stefan Leutenegger (s.leutenegger@imperial.ac.uk)
 *    Modified: Andreas Forster (an.forster@gmail.com)
 *********************************************************************************/

/**
 * @file ThreadedKFVio.cpp
 * @brief Source file for the ThreadedKFVio class.
 * @author Stefan Leutenegger
 * @author Andreas Forster
 */

#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <list>
#include <limits>
#include <map>
#include <memory>
#include <okvis/StationaryStartup.hpp>
#include <okvis/ceres/BenchFixtureConstraint.hpp>
#include <okvis/ThreadedKFVio.hpp>
#include <okvis/assert_macros.hpp>
#include <okvis/cameras/PinholeCamera.hpp>               // Sharmin
#include <okvis/cameras/RadialTangentialDistortion.hpp>  // Sharmin
#include <okvis/ceres/ImuError.hpp>
#include <string_view>
#include <utility>
#include <vector>
/// @Sharmin
#include <okvis/IdProvider.hpp>

int nNextId = 0;  // FIXME Sharmin To remove this global variable.
int numKF = 0;    // Sharmin: Number of keyframe

// Sharmin
template <typename Derived>
static Eigen::Matrix<typename Derived::Scalar, 3, 3> ypr2R(const Eigen::MatrixBase<Derived>& ypr) {
  typedef typename Derived::Scalar Scalar_t;

  Scalar_t y = ypr(0) / 180.0 * M_PI;
  Scalar_t p = ypr(1) / 180.0 * M_PI;
  Scalar_t r = ypr(2) / 180.0 * M_PI;

  Eigen::Matrix<Scalar_t, 3, 3> Rz;
  Rz << cos(y), -sin(y), 0, sin(y), cos(y), 0, 0, 0, 1;

  Eigen::Matrix<Scalar_t, 3, 3> Ry;
  Ry << cos(p), 0., sin(p), 0., 1., 0., -sin(p), 0., cos(p);

  Eigen::Matrix<Scalar_t, 3, 3> Rx;
  Rx << 1., 0., 0., 0., cos(r), -sin(r), 0., sin(r), cos(r);

  return Rz * Ry * Rx;
}

/// \brief okvis Main namespace of this package.
namespace okvis {

uint64_t frameCnt = 0;  // Sharmin

static const int max_camera_input_queue_size = 15;
static const okvis::Duration temporal_imu_data_overlap(
    0.02);  // overlap of imu data before and after two consecutive frames [seconds]

static startup::Mode startupMode() {
  static const auto mode = [] {
    const char* value = std::getenv("STAGE2_VIO_STARTUP_MODE");
    return startup::parseMode(value ? value : "");
  }();
  return mode;
}

#ifndef USE_MOCK
namespace {
bool traceVioStateEnabled() {
  static const bool enabled = [] {
    const char* value = std::getenv("STAGE2_VIO_STATE_TRACE");
    return value && std::string_view(value) == "1";
  }();
  return enabled;
}

// Call with estimator_mutex_ held. Count initialized landmark observations per
// camera, not unique landmarks or a separate geometric inlier calculation.
void traceVioState(const char* phase, const MultiFrame& frame, const Estimator& estimator,
                   const kinematics::Transformation& pose, const SpeedAndBias& speedAndBias) {
  const auto cameraCounts = [&](size_t camera) {
    size_t keypoints = 0;
    size_t matched = 0;
    if (camera < frame.numFrames()) {
      keypoints = frame.numKeypoints(camera);
      for (size_t k = 0; k < keypoints; ++k) {
        const auto id = frame.landmarkId(camera, k);
        if (id != 0 && estimator.isLandmarkAdded(id) && estimator.isLandmarkInitialized(id)) ++matched;
      }
    }
    return std::make_pair(keypoints, matched);
  };
  const auto [leftKeypoints, leftMatched] = cameraCounts(0);
  const auto [rightKeypoints, rightMatched] = cameraCounts(1);
  const auto q = pose.q();
  const auto p = pose.r();
  LOG(INFO) << std::setprecision(std::numeric_limits<double>::max_digits10)
            << "[STAGE2_VIO_STATE] phase=" << phase << " frame_ns=" << frame.timestamp().toNSec()
            << " frame_id=" << frame.id()
            << " qx=" << q.x() << " qy=" << q.y() << " qz=" << q.z() << " qw=" << q.w()
            << " px=" << p.x() << " py=" << p.y() << " pz=" << p.z()
            << " bgx=" << speedAndBias[3] << " bgy=" << speedAndBias[4] << " bgz=" << speedAndBias[5]
            << " bax=" << speedAndBias[6] << " bay=" << speedAndBias[7] << " baz=" << speedAndBias[8]
            << " kp_left=" << leftKeypoints << " kp_right=" << rightKeypoints
            << " matched_left=" << leftMatched << " matched_right=" << rightMatched;
}

void traceVioState(const char* phase, const MultiFrame& frame, const Estimator& estimator) {
  kinematics::Transformation pose;
  SpeedAndBias speedAndBias;
  if (!estimator.get_T_WS(frame.id(), pose) || !estimator.getSpeedAndBias(frame.id(), 0, speedAndBias)) {
    LOG(WARNING) << "[STAGE2_VIO_STATE_MISSING] phase=" << phase << " frame_ns=" << frame.timestamp().toNSec()
                 << " frame_id=" << frame.id();
    return;
  }
  traceVioState(phase, frame, estimator, pose, speedAndBias);
}
}  // namespace
#endif

#ifdef USE_MOCK
// Constructor for gmock.
ThreadedKFVio::ThreadedKFVio(okvis::VioParameters& parameters,
                             okvis::MockVioBackendInterface& estimator,
                             okvis::MockVioFrontendInterface& frontend)
    : speedAndBiases_propagated_(okvis::SpeedAndBias::Zero()),
      imu_params_(parameters.imu),
      repropagationNeeded_(false),
      frameSynchronizer_(okvis::FrameSynchronizer(parameters)),
      lastAddedImageTimestamp_(okvis::Time(0, 0)),
      optimizationDone_(true),
      estimator_(estimator),
      frontend_(frontend),
      parameters_(parameters),
      maxImuInputQueueSize_(60) {
  init();
}
#else
// Constructor.
ThreadedKFVio::ThreadedKFVio(okvis::VioParameters& parameters)
    : speedAndBiases_propagated_(okvis::SpeedAndBias::Zero()),
      imu_params_(parameters.imu),
      repropagationNeeded_(false),
      frameSynchronizer_(okvis::FrameSynchronizer(parameters)),
      lastAddedImageTimestamp_(okvis::Time(0, 0)),
      optimizationDone_(true),
      estimator_(),
      frontend_(parameters.nCameraSystem.numCameras()),
      parameters_(parameters),
      maxImuInputQueueSize_(2 * max_camera_input_queue_size * parameters.imu.rate /
                            parameters.sensors_information.cameraRate) {
  setBlocking(false);
  init();
}
#endif

// Initialises settings and calls startThreads().
void ThreadedKFVio::init() {
  if (startupMode() == startup::Mode::legacyReplay)
    LOG(WARNING) << "[STAGE2_STARTUP] legacy_replay is only for offline comparison";
  assert(parameters_.nCameraSystem.numCameras() > 0);
  numCameras_ = parameters_.nCameraSystem.numCameras();
  numCameraPairs_ = 1;
  kf_index_ = 0;  // Sharmin

  frontend_.setBriskDetectionOctaves(parameters_.optimization.detectionOctaves);
  frontend_.setBriskDetectionThreshold(parameters_.optimization.detectionThreshold);
  frontend_.setBriskDetectionMaximumKeypoints(parameters_.optimization.maxNoKeypoints);

  lastOptimizedStateTimestamp_ =
      okvis::Time(0.0) +
      temporal_imu_data_overlap;  // s.t. last_timestamp_ - overlap >= 0 (since okvis::time(-0.02) returns big number)
  lastAddedStateTimestamp_ =
      okvis::Time(0.0) +
      temporal_imu_data_overlap;  // s.t. last_timestamp_ - overlap >= 0 (since okvis::time(-0.02) returns big number)

  estimator_.addImu(parameters_.imu);
#ifndef USE_MOCK
  if (parameters_.sensorList.isSonarUsed) {
    estimator_.addSonar(parameters_.sonar);
  }
#endif
  for (size_t i = 0; i < numCameras_; ++i) {
    // parameters_.camera_extrinsics is never set (default 0's)...
    // do they ever change?
    estimator_.addCamera(parameters_.camera_extrinsics);
    cameraMeasurementsReceived_.emplace_back(
        std::shared_ptr<threadsafe::ThreadSafeQueue<okvis::CameraProcessingTask>>(
            new threadsafe::ThreadSafeQueue<okvis::CameraProcessingTask>()));
  }

  // set up windows so things don't crash on Mac OS
  if (parameters_.visualization.displayImages) {
    VioVisualizer::createDebugWindow();
  }

  startThreads();
}

// Start all threads.
void ThreadedKFVio::startThreads() {
  // consumer threads
  for (size_t i = 0; i < numCameras_; ++i) {
    frameConsumerThreads_.emplace_back(&ThreadedKFVio::frameConsumerLoop, this, i);
  }
  for (size_t i = 0; i < numCameraPairs_; ++i) {
    keypointConsumerThreads_.emplace_back(&ThreadedKFVio::matchingLoop, this);
  }
  imuConsumerThread_ = std::thread(&ThreadedKFVio::imuConsumerLoop, this);

  // Sharmin
  if (parameters_.sensorList.isDepthUsed) {
    depthConsumerThread_ = std::thread(&ThreadedKFVio::depthConsumerLoop, this);  // @Sharmin
  }

  positionConsumerThread_ = std::thread(&ThreadedKFVio::positionConsumerLoop, this);
  gpsConsumerThread_ = std::thread(&ThreadedKFVio::gpsConsumerLoop, this);
  magnetometerConsumerThread_ = std::thread(&ThreadedKFVio::magnetometerConsumerLoop, this);
  differentialConsumerThread_ = std::thread(&ThreadedKFVio::differentialConsumerLoop, this);

  // algorithm threads
  visualizationThread_ = std::thread(&ThreadedKFVio::visualizationLoop, this);
  optimizationThread_ = std::thread(&ThreadedKFVio::optimizationLoop, this);
  publisherThread_ = std::thread(&ThreadedKFVio::publisherLoop, this);
}

// Destructor. This calls Shutdown() for all threadsafe queues and joins all threads.
ThreadedKFVio::~ThreadedKFVio() {
  for (size_t i = 0; i < numCameras_; ++i) {
    cameraMeasurementsReceived_.at(i)->Shutdown();
  }
  keypointMeasurements_.Shutdown();
  matchedFrames_.Shutdown();
  imuMeasurementsReceived_.Shutdown();
  // Sharmin
  if (parameters_.sensorList.isDepthUsed) {
    depthMeasurementsReceived_.Shutdown();  // @Sharmin
  }

  optimizationResults_.Shutdown();
  visualizationData_.Shutdown();
  imuFrameSynchronizer_.shutdown();
  positionMeasurementsReceived_.Shutdown();

  // consumer threads
  for (size_t i = 0; i < numCameras_; ++i) {
    frameConsumerThreads_.at(i).join();
  }
  for (size_t i = 0; i < numCameraPairs_; ++i) {
    keypointConsumerThreads_.at(i).join();
  }
  imuConsumerThread_.join();
  // Sharmin
  if (parameters_.sensorList.isDepthUsed) {
    depthConsumerThread_.join();
  }
  // Sharmin

  positionConsumerThread_.join();
  gpsConsumerThread_.join();
  magnetometerConsumerThread_.join();
  differentialConsumerThread_.join();
  visualizationThread_.join();
  optimizationThread_.join();
  publisherThread_.join();

  /*okvis::kinematics::Transformation endPosition;
  estimator_.get_T_WS(estimator_.currentFrameId(), endPosition);
  std::stringstream s;
  s << endPosition.r();
  LOG(INFO) << "Sensor end position:\n" << s.str();
  LOG(INFO) << "Distance to origin: " << endPosition.r().norm();*/
#ifndef DEACTIVATE_TIMERS
  LOG(INFO) << okvis::timing::Timing::print();
#endif
}

// Add a new image.
bool ThreadedKFVio::addImage(const okvis::Time& stamp,
                             size_t cameraIndex,
                             const cv::Mat& image,
                             const std::vector<cv::KeyPoint>* keypoints,
                             bool* /*asKeyframe*/) {
  assert(cameraIndex < numCameras_);

  if (lastAddedImageTimestamp_ > stamp &&
      fabs((lastAddedImageTimestamp_ - stamp).toSec()) > parameters_.sensors_information.frameTimestampTolerance) {
    LOG(ERROR) << "Received image from the past. Dropping the image.";
    return false;
  }
  lastAddedImageTimestamp_ = stamp;

  std::shared_ptr<okvis::CameraMeasurement> frame = std::make_shared<okvis::CameraMeasurement>();
  frame->measurement.image = image;
  frame->timeStamp = stamp;
  frame->sensorId = cameraIndex;

  if (keypoints != nullptr) {
    frame->measurement.deliversKeypoints = true;
    frame->measurement.keypoints = *keypoints;
  } else {
    frame->measurement.deliversKeypoints = false;
  }

  CameraProcessingTask task;
  task.measurement = frame;

  if (blocking_) {
    return cameraMeasurementsReceived_[cameraIndex]->PushBlockingIfFull(task, 1);
  } else {
    const bool droppedOldest =
        cameraMeasurementsReceived_[cameraIndex]->PushNonBlockingDroppingIfFull(task, max_camera_input_queue_size);
    if (droppedOldest) {
      DLOG(WARNING) << "Oldest camera " << cameraIndex
                    << " input dropped because its queue reached "
                    << max_camera_input_queue_size << " frames.";
      return false;
    }
    return true;
  }
}

bool ThreadedKFVio::addImages(const okvis::Time& stamp, const std::vector<cv::Mat>& images) {
  OKVIS_ASSERT_TRUE(Exception, images.size() == numCameras_,
                    "addImages requires one image per configured camera");
  if (lastAddedImageTimestamp_ > stamp &&
      fabs((lastAddedImageTimestamp_ - stamp).toSec()) > parameters_.sensors_information.frameTimestampTolerance) {
    LOG(ERROR) << "Received synchronized rig frame from the past. Dropping it.";
    return false;
  }
  lastAddedImageTimestamp_ = stamp;

  auto multiFrame = std::make_shared<okvis::MultiFrame>(
      parameters_.nCameraSystem, stamp, okvis::IdProvider::instance().newId());
  auto synchronizedState = std::make_shared<SynchronizedFrameProcessingState>(multiFrame);
  std::vector<CameraProcessingTask> tasks(numCameras_);

  for (size_t cameraIndex = 0; cameraIndex < numCameras_; ++cameraIndex) {
    multiFrame->setImage(cameraIndex, images[cameraIndex]);
    auto measurement = std::make_shared<okvis::CameraMeasurement>();
    measurement->measurement.image = images[cameraIndex];
    measurement->measurement.deliversKeypoints = false;
    measurement->timeStamp = stamp;
    measurement->sensorId = cameraIndex;
    tasks[cameraIndex].measurement = std::move(measurement);
    tasks[cameraIndex].synchronizedState = synchronizedState;
  }

  bool inputLoss = false;
  // Keep the input callback non-blocking under load. If any per-camera queue
  // evicts an old task, cancel that task's complete rig frame so a partial
  // multiframe can never reach the estimator.
  for (size_t cameraIndex = 0; cameraIndex < numCameras_; ++cameraIndex) {
    CameraProcessingTask droppedTask;
    if (cameraMeasurementsReceived_[cameraIndex]->PushNonBlockingDroppingIfFull(
            tasks[cameraIndex], max_camera_input_queue_size, &droppedTask)) {
      inputLoss = true;
      if (droppedTask.synchronizedState &&
          !droppedTask.synchronizedState->cancelled.exchange(true, std::memory_order_acq_rel)) {
        DLOG(WARNING) << "Synchronized rig frame "
                      << droppedTask.synchronizedState->multiFrame->id()
                      << " at " << droppedTask.synchronizedState->multiFrame->timestamp()
                      << " cancelled because camera " << cameraIndex
                      << " input queue reached " << max_camera_input_queue_size;
      }
    }
  }
  return !inputLoss;
}

// Add an abstracted image observation.
bool ThreadedKFVio::addKeypoints(const okvis::Time& /*stamp*/,
                                 size_t /*cameraIndex*/,
                                 const std::vector<cv::KeyPoint>& /*keypoints*/,
                                 const std::vector<uint64_t>& /*landmarkIds*/,
                                 const cv::Mat& /*descriptors*/,
                                 bool* /*asKeyframe*/) {
  OKVIS_THROW(Exception,
              "ThreadedKFVio::addKeypoints() not implemented anymore since changes to _keypointMeasurements queue.");
  return false;
}

// @Sharmin
// Add depth measurement
bool ThreadedKFVio::addDepthMeasurement(const okvis::Time& stamp, double depth) {
  okvis::DepthMeasurement depth_measurement;

  // For storing the first depth data
  if (isFirstDepth_) {
    firstDepth_ = depth;
    isFirstDepth_ = false;

    LOG(INFO) << "First depth: " << depth;
  }

  depth_measurement.timeStamp = stamp;
  depth_measurement.measurement.depth = depth;

  if (blocking_) {
    depthMeasurementsReceived_.PushBlockingIfFull(depth_measurement, 1);
    return true;
  } else {
    depthMeasurementsReceived_.PushNonBlockingDroppingIfFull(depth_measurement, maxDepthInputQueueSize_);
    return depthMeasurementsReceived_.Size() == 1;
  }
}
// Sonar is optional aiding. Insert directly into a bounded timestamp-ordered
// buffer without a worker queue or a condition the visual pipeline must await.
bool ThreadedKFVio::addSonarMeasurement(const okvis::Time& stamp, double range, double heading) {
  if (!parameters_.sensorList.isSonarUsed || !std::isfinite(range) || range <= 0.0 ||
      !std::isfinite(heading) || stamp.isZero()) {
    return false;
  }

  std::lock_guard<std::mutex> lock(sonarMeasurements_mutex_);
  if (stamp <= sonarWindowClosedThrough_ || stamp <= latestSonarInputTimestamp_) {
    ++sonarRejectedTimestamps_;
    return false;
  }

  okvis::SonarMeasurement measurement;
  measurement.timeStamp = stamp;
  measurement.measurement.range = range;
  measurement.measurement.heading = heading;
  sonarMeasurements_.push_back(measurement);
  latestSonarInputTimestamp_ = stamp;
  if (sonarMeasurements_.size() > kMaxBufferedSonarMeasurements) {
    sonarMeasurements_.pop_front();
    ++sonarBufferOverflows_;
  }
  return true;
}

// Add an IMU measurement.
bool ThreadedKFVio::addImuMeasurement(const okvis::Time& stamp,
                                      const Eigen::Vector3d& alpha,
                                      const Eigen::Vector3d& omega) {
  okvis::ImuMeasurement imu_measurement;
  imu_measurement.measurement.accelerometers = alpha;
  imu_measurement.measurement.gyroscopes = omega;
  imu_measurement.timeStamp = stamp;

  if (blocking_) {
    imuMeasurementsReceived_.PushBlockingIfFull(imu_measurement, 1);
    return true;
  } else {
    imuMeasurementsReceived_.PushNonBlockingDroppingIfFull(imu_measurement, maxImuInputQueueSize_);
    return imuMeasurementsReceived_.Size() == 1;
  }
}

// Add a position measurement.
void ThreadedKFVio::addPositionMeasurement(const okvis::Time& stamp,
                                           const Eigen::Vector3d& position,
                                           const Eigen::Vector3d& positionOffset,
                                           const Eigen::Matrix3d& positionCovariance) {
  okvis::PositionMeasurement position_measurement;
  position_measurement.measurement.position = position;
  position_measurement.measurement.positionOffset = positionOffset;
  position_measurement.measurement.positionCovariance = positionCovariance;
  position_measurement.timeStamp = stamp;

  if (blocking_) {
    positionMeasurementsReceived_.PushBlockingIfFull(position_measurement, 1);
    return;
  } else {
    positionMeasurementsReceived_.PushNonBlockingDroppingIfFull(position_measurement, maxPositionInputQueueSize_);
    return;
  }
}

// Add a GPS measurement.
void ThreadedKFVio::addGpsMeasurement(const okvis::Time&,
                                      double,
                                      double,
                                      double,
                                      const Eigen::Vector3d&,
                                      const Eigen::Matrix3d&) {
  OKVIS_THROW(Exception, "GPS measurements not supported")
}

// Add a magnetometer measurement.
void ThreadedKFVio::addMagnetometerMeasurement(const okvis::Time&, const Eigen::Vector3d&, double) {
  OKVIS_THROW(Exception, "Magnetometer measurements not supported")
}

// Add a static pressure measurement.
void ThreadedKFVio::addBarometerMeasurement(const okvis::Time&, double, double) {
  OKVIS_THROW(Exception, "Barometer measurements not supported")
}

// Add a differential pressure measurement.
void ThreadedKFVio::addDifferentialPressureMeasurement(const okvis::Time&, double, double) {
  OKVIS_THROW(Exception, "Differential pressure measurements not supported")
}

// Set the blocking variable that indicates whether the addMeasurement() functions
// should return immediately (blocking=false), or only when the processing is complete.
void ThreadedKFVio::setBlocking(bool blocking) {
  blocking_ = blocking;
  // disable time limit for optimization
  if (blocking_) {
    std::lock_guard<std::mutex> lock(estimator_mutex_);
    estimator_.setOptimizationTimeLimit(-1.0, parameters_.optimization.max_iterations);
  }
}

// Loop to process frames from camera with index cameraIndex
void ThreadedKFVio::frameConsumerLoop(size_t cameraIndex) {
  CameraProcessingTask task;
  std::shared_ptr<okvis::CameraMeasurement> frame;
  std::shared_ptr<okvis::MultiFrame> multiFrame;
  TimerSwitchable beforeDetectTimer("1.1 frameLoopBeforeDetect" + std::to_string(cameraIndex), true);
  TimerSwitchable waitForFrameSynchronizerMutexTimer(
      "1.1.1 waitForFrameSynchronizerMutex" + std::to_string(cameraIndex), true);
  TimerSwitchable addNewFrameToSynchronizerTimer("1.1.2 addNewFrameToSynchronizer" + std::to_string(cameraIndex), true);
  TimerSwitchable waitForStateVariablesMutexTimer("1.1.3 waitForStateVariablesMutex" + std::to_string(cameraIndex),
                                                  true);
  TimerSwitchable propagationTimer("1.1.4 propagationTimer" + std::to_string(cameraIndex), true);
  TimerSwitchable detectTimer("1.2 detectAndDescribe" + std::to_string(cameraIndex), true);
  TimerSwitchable afterDetectTimer("1.3 afterDetect" + std::to_string(cameraIndex), true);
  TimerSwitchable waitForFrameSynchronizerMutexTimer2(
      "1.3.1 waitForFrameSynchronizerMutex2" + std::to_string(cameraIndex), true);
  TimerSwitchable waitForMatchingThreadTimer("1.4 waitForMatchingThread" + std::to_string(cameraIndex), true);

  for (;;) {
    // get data and check for termination request
    if (cameraMeasurementsReceived_[cameraIndex]->PopBlocking(&task) == false) {
      return;
    }
    frame = task.measurement;
    beforeDetectTimer.start();
    if (task.synchronizedState) {
      multiFrame = task.synchronizedState->multiFrame;
    } else {  // lock the frame synchronizer for legacy independent image input
      waitForFrameSynchronizerMutexTimer.start();
      std::lock_guard<std::mutex> lock(frameSynchronizer_mutex_);
      waitForFrameSynchronizerMutexTimer.stop();
      // add new frame to frame synchronizer and get the MultiFrame containing it
      addNewFrameToSynchronizerTimer.start();
      multiFrame = frameSynchronizer_.addNewFrame(frame);
      addNewFrameToSynchronizerTimer.stop();
    }  // unlock frameSynchronizer only now as we can be sure that not two states are added for the same timestamp
    okvis::kinematics::Transformation T_WS;
    okvis::Time lastTimestamp;
    okvis::SpeedAndBias speedAndBiases;
    // copy last state variables
    {
      waitForStateVariablesMutexTimer.start();
      std::lock_guard<std::mutex> lock(lastState_mutex_);
      waitForStateVariablesMutexTimer.stop();
      T_WS = lastOptimized_T_WS_;
      speedAndBiases = lastOptimizedSpeedAndBiases_;
      lastTimestamp = lastOptimizedStateTimestamp_;
      // std::cout<< "lastOptimizedStateTimestamp_: "<< lastOptimizedStateTimestamp_ << std::endl;
    }

    // Pressure and sonar are optional aiding, selected only at state insertion.

    // -- get relevant imu messages for new state
    okvis::Time imuDataEndTime = multiFrame->timestamp() + temporal_imu_data_overlap;
    okvis::Time imuDataBeginTime = lastTimestamp - temporal_imu_data_overlap;

    OKVIS_ASSERT_TRUE_DBG(
        Exception, imuDataBeginTime < imuDataEndTime, "imu data end time is smaller than begin time.");

    // wait until all relevant imu messages have arrived and check for termination request
    if (imuFrameSynchronizer_.waitForUpToDateImuData(okvis::Time(imuDataEndTime)) == false) {
      return;
    }
    OKVIS_ASSERT_TRUE_DBG(Exception,
                          imuDataEndTime < imuMeasurements_.back().timeStamp,
                          "Waiting for up to date imu data seems to have failed!");

    okvis::ImuMeasurementDeque imuData = getImuMeasurments(imuDataBeginTime, imuDataEndTime);

    // if imu_data is empty, either end_time > begin_time or
    // no measurements in timeframe, should not happen, as we waited for measurements
    if (imuData.size() == 0) {
      LOG(WARNING) << "[FRAME_PIPELINE_SKIP] reason=empty_imu camera=" << cameraIndex
                   << " id=" << multiFrame->id() << " timestamp=" << multiFrame->timestamp();
      beforeDetectTimer.stop();
      continue;
    }

    if (imuData.front().timeStamp > frame->timeStamp) {
      LOG(WARNING) << "[FRAME_PIPELINE_SKIP] reason=imu_starts_after_frame camera=" << cameraIndex
                   << " id=" << multiFrame->id() << " timestamp=" << multiFrame->timestamp()
                   << " oldest_imu_timestamp=" << imuData.front().timeStamp;
      beforeDetectTimer.stop();
      continue;
    }

    // get T_WC(camIndx) for detectAndDescribe()
    const bool legacy = startupMode() == startup::Mode::legacyReplay;
    const bool haveState = legacy ? estimator_.numFrames() != 0 :
                                    lastTimestamp != okvis::Time(0.0) + temporal_imu_data_overlap;
    if (!haveState) {
      // Provisional tilt for the detector does not establish a navigation state.
      bool success = okvis::Estimator::initPoseFromImu(imuData, T_WS);
      if (legacy) {
        std::lock_guard<std::mutex> lock(lastState_mutex_);
        lastOptimized_T_WS_ = T_WS;
        lastOptimizedSpeedAndBiases_.setZero();
        lastOptimizedSpeedAndBiases_.segment<3>(6) = imu_params_.a0;
        lastOptimizedStateTimestamp_ = multiFrame->timestamp();
      }
      OKVIS_ASSERT_TRUE_DBG(Exception, success, "pose could not be initialized from imu measurements.");
      if (!success) {
        LOG(WARNING) << "[FRAME_PIPELINE_SKIP] reason=imu_pose_initialization_failed camera=" << cameraIndex
                     << " id=" << multiFrame->id() << " timestamp=" << multiFrame->timestamp();
        beforeDetectTimer.stop();
        continue;
      }
    } else {
      // get old T_WS
      propagationTimer.start();
      okvis::ceres::ImuError::propagation(
          imuData, parameters_.imu, T_WS, speedAndBiases, lastTimestamp, multiFrame->timestamp());
      propagationTimer.stop();
    }
    okvis::kinematics::Transformation T_WC = T_WS * (*parameters_.nCameraSystem.T_SC(frame->sensorId));
    beforeDetectTimer.stop();
    detectTimer.start();
    frontend_.detectAndDescribe(frame->sensorId, multiFrame, T_WC, nullptr);
    detectTimer.stop();
    afterDetectTimer.start();

    bool push = false;
    if (task.synchronizedState) {
      const size_t completedCameras =
          task.synchronizedState->completedCameras.fetch_add(1, std::memory_order_acq_rel) + 1;
      OKVIS_ASSERT_TRUE_DBG(Exception, completedCameras <= numCameras_,
                            "Synchronized multiframe completion count exceeds camera count");
      push = completedCameras == numCameras_ &&
             !task.synchronizedState->cancelled.load(std::memory_order_acquire);
    } else {  // report completion for legacy independent image input
      waitForFrameSynchronizerMutexTimer2.start();
      std::lock_guard<std::mutex> lock(frameSynchronizer_mutex_);
      waitForFrameSynchronizerMutexTimer2.stop();
      const bool completionRecorded =
          frameSynchronizer_.detectionEndedForMultiFrame(multiFrame->id(), cameraIndex);
      if (!completionRecorded) {
        LOG(WARNING) << "[FRAME_SYNC_LATE_COMPLETION] camera=" << cameraIndex
                     << " id=" << multiFrame->id() << " timestamp=" << multiFrame->timestamp();
      }

      if (frameSynchronizer_.detectionCompletedForAllCameras(multiFrame->id())) {
        // LOG(INFO) << "detection completed for multiframe with id "<< multi_frame->id();
        push = true;
      }
    }
    afterDetectTimer.stop();
    if (push) {
      // use queue size 1 to propagate a congestion to the _cameraMeasurementsReceived queue
      // and check for termination request
      waitForMatchingThreadTimer.start();
      if (keypointMeasurements_.PushBlockingIfFull(multiFrame, 1) == false) {
        return;
      }
      waitForMatchingThreadTimer.stop();
    }
  }
}

// Loop that matches frames with existing frames.
void ThreadedKFVio::matchingLoop() {
  TimerSwitchable prepareToAddStateTimer("2.1 prepareToAddState", true);
  TimerSwitchable waitForOptimizationTimer("2.2 waitForOptimization", true);
  TimerSwitchable addStateTimer("2.3 addState", true);
  TimerSwitchable matchingTimer("2.4 matching", true);
  std::string_view lastStartupWait;

  for (;;) {
    // get new frame
    std::shared_ptr<okvis::MultiFrame> frame;

    // get data and check for termination request
    if (keypointMeasurements_.PopBlocking(&frame) == false) return;

    const auto mode = startupMode();
    if (mode == startup::Mode::unconfirmed) {
      if (lastStartupWait.empty()) {
        lastStartupWait = "stationary_support_unconfirmed";
        LOG(WARNING) << "[STAGE2_STARTUP] not_ready reason=" << lastStartupWait;
      }
      continue;
    }

    prepareToAddStateTimer.start();
    // -- get relevant imu messages for new state
    okvis::Time imuDataEndTime = frame->timestamp() + temporal_imu_data_overlap;
    okvis::Time imuDataBeginTime = lastAddedStateTimestamp_ - temporal_imu_data_overlap;

    OKVIS_ASSERT_TRUE_DBG(Exception,
                          imuDataBeginTime < imuDataEndTime,
                          "imu data end time is smaller than begin time."
                              << "current frametimestamp " << frame->timestamp() << " (id: " << frame->id()
                              << "last timestamp         " << lastAddedStateTimestamp_
                              << " (id: " << estimator_.currentFrameId());

    // wait until all relevant imu messages have arrived and check for termination request
    if (imuFrameSynchronizer_.waitForUpToDateImuData(okvis::Time(imuDataEndTime)) == false) return;
    OKVIS_ASSERT_TRUE_DBG(Exception,
                          imuDataEndTime < imuMeasurements_.back().timeStamp,
                          "Waiting for up to date imu data seems to have failed!");

    okvis::ImuMeasurementDeque imuData = getImuMeasurments(imuDataBeginTime, imuDataEndTime);

    prepareToAddStateTimer.stop();
    // if imu_data is empty, either end_time > begin_time or
    // no measurements in timeframe, should not happen, as we waited for measurements
    if (imuData.size() == 0) continue;

    // Depth data
    okvis::DepthMeasurementDeque depthData;
    if (parameters_.sensorList.isDepthUsed) {
      // -- get relevant depth message for new state
      okvis::Time depthDataEndTime = frame->timestamp();
      okvis::Time depthDataBeginTime = lastAddedStateTimestamp_;
      depthData = getDepthMeasurements(depthDataBeginTime, depthDataEndTime);
    }

    // End @sharmin

    // make sure that optimization of last frame is over.
    // TODO If we didn't actually 'pop' the _matchedFrames queue until after optimization this would not be necessary
    {
      waitForOptimizationTimer.start();
      std::unique_lock<std::mutex> l(estimator_mutex_);
      while (!optimizationDone_) optimizationNotification_.wait(l);
      waitForOptimizationTimer.stop();
      addStateTimer.start();
      okvis::Time t0Matching = okvis::Time::now();
      bool asKeyframe = false;
      const okvis::Time frameTimestamp = frame->timestamp();
      const okvis::Time sonarWindowStart = lastAddedStateTimestamp_;
      const bool firstSupportedState = mode == startup::Mode::supported && estimator_.numFrames() == 0;
      static const bool benchFixtureOptIn = [] {
        const char* value = std::getenv("STAGE2_VIO_BENCH_PINNED");
        return bench_fixture::optIn(value ? value : "", startupMode() == startup::Mode::supported);
      }();
      if (firstSupportedState) {
        const char* reason = startup::selectStationaryPrefix(
            mode, firstStartupImuStampNs_.load(), frameTimestamp.toNSec(),
            imu_params_.rate, imu_params_.g, imuData);
        if (reason) {
          if (lastStartupWait != reason) {
            lastStartupWait = reason;
            LOG(WARNING) << "[STAGE2_STARTUP] not_ready reason=" << reason;
          }
          addStateTimer.stop();
          continue;
        }
      }
      const auto firstImu = firstStartupImuStampNs_.load();
      const auto fixtureCutoff = benchFixtureOptIn ? bench_fixture::cutoff(firstImu) : 0;
      if (firstSupportedState && bench_fixture::applies(firstImu, fixtureCutoff, frameTimestamp.toNSec()))
        estimator_.configureBenchFixture(firstImu);
      okvis::SonarMeasurementDeque sonarData;
      if (parameters_.sensorList.isSonarUsed && estimator_.numFrames() > 0) {
        // Select once, after the preceding state optimization. An empty window
        // is valid, and the first state has no preceding pose for beam timing.
        sonarData = getSonarMeasurements(sonarWindowStart, frameTimestamp);
      }
      if (estimator_.addStates(frame, imuData, asKeyframe, sonarData, depthData,
                               depthData.empty() ? 0.0 : firstDepth_)) {
        if (bench_fixture::applies(firstImu, fixtureCutoff, frameTimestamp.toNSec())) {
          LOG(INFO) << "[STAGE2_BENCH_FIXTURE] source_ns=" << frameTimestamp.toNSec()
                    << " first_imu_ns=" << firstImu << " cutoff_ns=" << fixtureCutoff;
        }
        if (firstSupportedState) {
          LOG(INFO) << "[STAGE2_STARTUP] initialized_from_supported_stationary"
                    << " frame_ns=" << frameTimestamp.toNSec()
                    << " first_imu_ns=" << imuData.front().timeStamp.toNSec()
                    << " last_imu_ns=" << imuData.back().timeStamp.toNSec()
                    << " imu_samples=" << imuData.size();
        }
#ifndef USE_MOCK
        if (traceVioStateEnabled()) {
          const auto traceStart = okvis::Time::now();
          traceVioState("propagated", *frame, estimator_);
          t0Matching += okvis::Time::now() - traceStart;
        }
#endif
        if (parameters_.sensorList.isSonarUsed) {
          closeSonarWindow(sonarWindowStart, frameTimestamp, sonarData.size());
        }
        lastAddedStateTimestamp_ = frameTimestamp;
        addStateTimer.stop();
      } else {
        LOG(ERROR) << "Failed to add state! will drop multiframe.";
        addStateTimer.stop();
        continue;
      }

      // -- matching keypoints, initialising landmarks etc.
      okvis::kinematics::Transformation T_WS;
      estimator_.get_T_WS(frame->id(), T_WS);
      matchingTimer.start();
      frontend_.dataAssociationAndInitialization(estimator_, T_WS, parameters_, map_, frame, &asKeyframe);
      matchingTimer.stop();
#ifndef USE_MOCK
      if (traceVioStateEnabled()) {
        const auto traceStart = okvis::Time::now();
        traceVioState("associated", *frame, estimator_);
        t0Matching += okvis::Time::now() - traceStart;
      }
#endif
      if (asKeyframe) estimator_.setKeyframe(frame->id(), asKeyframe);
      if (!blocking_) {
        double timeLimit =
            parameters_.optimization.timeLimitForMatchingAndOptimization - (okvis::Time::now() - t0Matching).toSec();
        estimator_.setOptimizationTimeLimit(std::max<double>(0.0, timeLimit), parameters_.optimization.min_iterations);
        static const bool stage2TraceBudget = std::getenv("STAGE2_VIO_SOLVER_TRACE") != nullptr;
        if (stage2TraceBudget) {
          LOG(INFO) << "[ENTRY29_REMAIN] frame_ns=" << frameTimestamp.toNSec()
                    << " remaining_ms=" << std::setprecision(17) << timeLimit * 1000.0;
        }
      }
      optimizationDone_ = false;
    }  // unlock estimator_mutex_

    // use queue size 1 to propagate a congestion to the _matchedFrames queue
    if (matchedFrames_.PushBlockingIfFull(frame, 1) == false) return;
  }
}

// Loop to process IMU measurements.
void ThreadedKFVio::imuConsumerLoop() {
  okvis::ImuMeasurement data;
  TimerSwitchable processImuTimer("0 processImuMeasurements", true);
  for (;;) {
    // get data and check for termination request
    if (imuMeasurementsReceived_.PopBlocking(&data) == false) return;
    processImuTimer.start();
    okvis::Time start;
    const okvis::Time* end;  // do not need to copy end timestamp
    const bool legacy = startupMode() == startup::Mode::legacyReplay;
    const bool haveOptimizedState = optimizedStartupState_.load();
    const bool publishPropagation =
        parameters_.publishing.publishImuPropagatedState && (legacy || haveOptimizedState);
    {
      std::lock_guard<std::mutex> imuLock(imuMeasurements_mutex_);
      OKVIS_ASSERT_TRUE(Exception,
                        imuMeasurements_.empty() || imuMeasurements_.back().timeStamp < data.timeStamp,
                        "IMU measurement from the past received");

      if (publishPropagation) {
        if (!repropagationNeeded_ && imuMeasurements_.size() > 0) {
          start = imuMeasurements_.back().timeStamp;
        } else if (repropagationNeeded_) {
          std::lock_guard<std::mutex> lastStateLock(lastState_mutex_);
          start = lastOptimizedStateTimestamp_;
          T_WS_propagated_ = lastOptimized_T_WS_;
          speedAndBiases_propagated_ = lastOptimizedSpeedAndBiases_;
          repropagationNeeded_ = false;
        } else
          start = okvis::Time(0, 0);
        end = &data.timeStamp;
      }
      imuMeasurements_.push_back(data);
      if (!legacy && !haveOptimizedState) {
        if (!firstStartupImuStampNs_.load()) firstStartupImuStampNs_.store(data.timeStamp.toNSec());
        // Bound the pre-initialization buffer without moving the original
        // confirmed interval forward when a frame is rejected.
        while (imuMeasurements_.size() > 2 &&
               data.timeStamp.toNSec() - imuMeasurements_[1].timeStamp.toNSec() >
                   startup::confirmationNs + 1000000000ULL)
          imuMeasurements_.pop_front();
      }
    }  // unlock _imuMeasurements_mutex

    // notify other threads that imu data with timeStamp is here.
    imuFrameSynchronizer_.gotImuData(data.timeStamp);

    if (publishPropagation) {
      Eigen::Matrix<double, 15, 15> covariance;
      Eigen::Matrix<double, 15, 15> jacobian;

      frontend_.propagation(imuMeasurements_,
                            imu_params_,
                            T_WS_propagated_,
                            speedAndBiases_propagated_,
                            start,
                            *end,
                            &covariance,
                            &jacobian);
      OptimizationResults result;
      result.stamp = *end;
      result.T_WS = T_WS_propagated_;
      result.speedAndBiases = speedAndBiases_propagated_;
      result.omega_S = imuMeasurements_.back().measurement.gyroscopes - speedAndBiases_propagated_.segment<3>(3);
      for (size_t i = 0; i < parameters_.nCameraSystem.numCameras(); ++i) {
        result.vector_of_T_SCi.push_back(okvis::kinematics::Transformation(*parameters_.nCameraSystem.T_SC(i)));
      }
      result.onlyPublishLandmarks = false;
      optimizationResults_.PushNonBlockingDroppingIfFull(result, 1);
    }
    processImuTimer.stop();
  }
}

// @Sharmin
// Loop to process depth measurements.
void ThreadedKFVio::depthConsumerLoop() {
  okvis::DepthMeasurement data;
  TimerSwitchable processDepthTimer("0 processDepthMeasurements", true);
  for (;;) {
    // get data and check for termination request
    if (depthMeasurementsReceived_.PopBlocking(&data) == false) return;
    processDepthTimer.start();
    okvis::Time start;
    const okvis::Time* end;  // do not need to copy end timestamp
    {
      std::lock_guard<std::mutex> depthLock(depthMeasurements_mutex_);
      OKVIS_ASSERT_TRUE(Exception,
                        depthMeasurements_.empty() || depthMeasurements_.back().timeStamp < data.timeStamp,
                        "Depth measurement from the past received");
      if (depthMeasurements_.size() > 0)
        start = depthMeasurements_.back().timeStamp;
      else
        start = okvis::Time(0, 0);
      end = &data.timeStamp;
      depthMeasurements_.push_back(data);
    }  // unlock depthMeasurements_mutex_

    // notify other threads that depth data with timeStamp is here.
    // depthFrameSynchronizer_.gotDepthData(data.timeStamp);

    processDepthTimer.stop();
  }
}

// Loop to process position measurements.
void ThreadedKFVio::positionConsumerLoop() {
  okvis::PositionMeasurement data;
  for (;;) {
    // get data and check for termination request
    if (positionMeasurementsReceived_.PopBlocking(&data) == false) return;
    // collect
    {
      std::lock_guard<std::mutex> positionLock(positionMeasurements_mutex_);
      positionMeasurements_.push_back(data);
    }
  }
}

// Loop to process GPS measurements.
void ThreadedKFVio::gpsConsumerLoop() {}

// Loop to process magnetometer measurements.
void ThreadedKFVio::magnetometerConsumerLoop() {}

// Loop to process differential pressure measurements.
void ThreadedKFVio::differentialConsumerLoop() {}

// Loop that visualizes completed frames.
void ThreadedKFVio::visualizationLoop() {
  okvis::VioVisualizer visualizer_(parameters_);
  for (;;) {
    VioVisualizer::VisualizationData::Ptr new_data;
    if (visualizationData_.PopBlocking(&new_data) == false) return;
    // visualizer_.showDebugImages(new_data);
    std::vector<cv::Mat> out_images(parameters_.nCameraSystem.numCameras());
    for (size_t i = 0; i < parameters_.nCameraSystem.numCameras(); ++i) {
      out_images[i] = visualizer_.drawMatches(new_data, i);
    }
    if (parameters_.visualization.displayImages) {
      out_images.push_back(VioVisualizer::composeOverview(out_images));
    }
    displayImages_.PushNonBlockingDroppingIfFull(out_images, 1);
  }
}

// trigger display (needed because OSX won't allow threaded display)
void ThreadedKFVio::display() {
  std::vector<cv::Mat> out_images;
  if (displayImages_.Size() == 0) return;
  if (displayImages_.PopBlocking(&out_images) == false) return;
  // draw
  for (size_t im = 0; im < parameters_.nCameraSystem.numCameras(); im++) {
    if (debugImgCallback_) {
      debugImgCallback_(lastOptimizedStateTimestamp_, im, out_images[im]);
    }

  }
  if (parameters_.visualization.displayImages && out_images.size() > numCameras_ &&
      !out_images.back().empty()) {
    cv::imshow(VioVisualizer::debugWindowName(), out_images.back());
  }
  cv::waitKey(1);
}

// Get a subset of the recorded IMU measurements.
okvis::ImuMeasurementDeque ThreadedKFVio::getImuMeasurments(okvis::Time& imuDataBeginTime,
                                                            okvis::Time& imuDataEndTime) {
  std::lock_guard<std::mutex> lock(imuMeasurements_mutex_);
  // sanity checks:
  // if end time is smaller than begin time, return empty queue.
  // if begin time is larger than newest imu time, return empty queue.
  if (imuMeasurements_.empty() || imuDataEndTime < imuDataBeginTime ||
      imuDataBeginTime > imuMeasurements_.back().timeStamp)
    return okvis::ImuMeasurementDeque();

  // get iterator to imu data before previous frame
  okvis::ImuMeasurementDeque::iterator first_imu_package = imuMeasurements_.begin();
  okvis::ImuMeasurementDeque::iterator last_imu_package = imuMeasurements_.end();
  // TODO go backwards through queue. Is probably faster.
  for (auto iter = imuMeasurements_.begin(); iter != imuMeasurements_.end(); ++iter) {
    // move first_imu_package iterator back until iter->timeStamp is higher than requested begintime
    if (iter->timeStamp <= imuDataBeginTime) first_imu_package = iter;

    // set last_imu_package iterator as soon as we hit first timeStamp higher than requested endtime & break
    if (iter->timeStamp >= imuDataEndTime) {
      last_imu_package = iter;
      // since we want to include this last imu measurement in returned Deque we
      // increase last_imu_package iterator once.
      ++last_imu_package;
      break;
    }
  }

  // create copy of imu buffer
  return okvis::ImuMeasurementDeque(first_imu_package, last_imu_package);
}

// @Sharmin
// Use only measurements belonging to this state interval, (begin, end].
okvis::DepthMeasurementDeque ThreadedKFVio::getDepthMeasurements(okvis::Time& beginTime, okvis::Time& endTime) {
  std::lock_guard<std::mutex> lock(depthMeasurements_mutex_);
  if (!(beginTime < endTime)) {
    return {};
  }
  const auto compare = [](const okvis::Time& time, const okvis::DepthMeasurement& measurement) {
    return time < measurement.timeStamp;
  };
  const auto first = std::upper_bound(depthMeasurements_.begin(), depthMeasurements_.end(), beginTime, compare);
  const auto last = std::upper_bound(first, depthMeasurements_.end(), endTime, compare);
  return okvis::DepthMeasurementDeque(first, last);
}

okvis::SonarMeasurementDeque ThreadedKFVio::getSonarMeasurements(const okvis::Time& beginTime,
                                                                 const okvis::Time& endTime) {
  if (endTime <= beginTime) {
    return {};
  }

  std::lock_guard<std::mutex> lock(sonarMeasurements_mutex_);
  const auto compare = [](const okvis::Time& time, const okvis::SonarMeasurement& measurement) {
    return time < measurement.timeStamp;
  };
  const auto first = std::upper_bound(sonarMeasurements_.begin(), sonarMeasurements_.end(), beginTime, compare);
  const auto last = std::upper_bound(first, sonarMeasurements_.end(), endTime, compare);
  return okvis::SonarMeasurementDeque(first, last);
}

void ThreadedKFVio::closeSonarWindow(const okvis::Time& beginTime, const okvis::Time& endTime,
                                     size_t selectedCount) {
  size_t rejectedTimestamps = 0;
  size_t bufferOverflows = 0;
  {
    std::lock_guard<std::mutex> lock(sonarMeasurements_mutex_);
    sonarWindowClosedThrough_ = endTime;
    // Discard anything from a committed window, including data delivered after
    // its snapshot. Keep newer beams for a later state.
    while (!sonarMeasurements_.empty() && sonarMeasurements_.front().timeStamp <= endTime) {
      sonarMeasurements_.pop_front();
    }
    rejectedTimestamps = sonarRejectedTimestamps_;
    bufferOverflows = sonarBufferOverflows_;
  }

  static const bool traceSonar = [] {
    const char* value = std::getenv("STAGE2_SONAR_FACTOR_TRACE");
    return value && std::string_view(value) == "1";
  }();
  if (traceSonar) {
    LOG(INFO) << "[STAGE2_SONAR_WINDOW] begin_ns=" << beginTime.toNSec()
              << " frame_ns=" << endTime.toNSec() << " candidate_count=" << selectedCount
              << " timestamp_rejections_total=" << rejectedTimestamps
              << " buffer_overflows_total=" << bufferOverflows;
  }
}

// Remove IMU measurements from the internal buffer.
int ThreadedKFVio::deleteImuMeasurements(const okvis::Time& eraseUntil) {
  std::lock_guard<std::mutex> lock(imuMeasurements_mutex_);
  if (imuMeasurements_.front().timeStamp > eraseUntil) return 0;

  okvis::ImuMeasurementDeque::iterator eraseEnd;
  int removed = 0;
  for (auto it = imuMeasurements_.begin(); it != imuMeasurements_.end(); ++it) {
    eraseEnd = it;
    if (it->timeStamp >= eraseUntil) break;
    ++removed;
  }

  imuMeasurements_.erase(imuMeasurements_.begin(), eraseEnd);

  return removed;
}

// Loop that performs the optimization and marginalisation.
void ThreadedKFVio::optimizationLoop() {
  const stage2_relative::Replay relativeReplay;
  std::size_t nextRelativeMeasurement = 0;
  TimerSwitchable optimizationTimer("3.1 optimization", true);
  TimerSwitchable marginalizationTimer("3.2 marginalization", true);
  TimerSwitchable afterOptimizationTimer("3.3 afterOptimization", true);

  for (;;) {
    std::shared_ptr<okvis::MultiFrame> frame_pairs;
    VioVisualizer::VisualizationData::Ptr visualizationDataPtr;
    okvis::Time deleteImuMeasurementsUntil(0, 0);
    if (matchedFrames_.PopBlocking(&frame_pairs) == false) return;
    OptimizationResults result;
    {
      std::lock_guard<std::mutex> l(estimator_mutex_);
      optimizationTimer.start();
      // if(frontend_.isInitialized()){
      std::vector<std::function<void()>> relativePost;
      const std::uint64_t currentSourceNs = frame_pairs->timestamp().toNSec();
      while (nextRelativeMeasurement < relativeReplay.measurements.size() &&
             relativeReplay.measurements[nextRelativeMeasurement].availableNs <= currentSourceNs) {
        const auto& measurement = relativeReplay.measurements[nextRelativeMeasurement++];
        auto post = estimator_.stage2RelativeHorizontal(measurement,currentSourceNs,relativeReplay.enabled);
        if (post) relativePost.push_back(std::move(post));
      }
      if (relativeReplay.streaming) {
        for (const auto& pending : stage2RelativeStream_.drainReady(currentSourceNs)) {
          const auto& m = pending.measurement;
          const bool stale = pending.expiredAt(currentSourceNs);
          LOG(INFO) << "[STAGE2_RELATIVE_XY_STREAM_DRAIN] status=" << (stale ? "stale_in_queue" : "ready")
                    << " received_ns=" << pending.receivedNs << " ready_ns=" << pending.readyNs()
                    << " reference_ns=" << m.referenceNs << " moving_ns=" << m.movingNs
                    << " available_ns=" << m.availableNs << " frame_ns=" << currentSourceNs;
          if (stale) continue;
          auto post = estimator_.stage2RelativeHorizontal(m,currentSourceNs,relativeReplay.enabled);
          if (post) relativePost.push_back(std::move(post));
        }
      }
      estimator_.optimize(parameters_.optimization.max_iterations, 1, false);
      for (const auto& post : relativePost) post();
      //}
      /*if (estimator_.numFrames() > 0 && !frontend_.isInitialized()){
        // undo translation
        for(size_t n=0; n<estimator_.numFrames(); ++n){
          okvis::kinematics::Transformation T_WS_0;
          estimator_.get_T_WS(estimator_.frameIdByAge(n),T_WS_0);
          Eigen::Matrix4d T_WS_0_mat = T_WS_0.T();
          T_WS_0_mat.topRightCorner<3,1>().setZero();
          estimator_.set_T_WS(estimator_.frameIdByAge(n),okvis::kinematics::Transformation(T_WS_0_mat));
          okvis::SpeedAndBias sb_0 = okvis::SpeedAndBias::Zero();
          if(estimator_.getSpeedAndBias(estimator_.frameIdByAge(n), 0, sb_0)){
            sb_0.head<3>().setZero();
            estimator_.setSpeedAndBias(estimator_.frameIdByAge(n), 0, sb_0);
          }
        }
      }*/

      optimizationTimer.stop();

      // get timestamp of last frame in IMU window. Need to do this before marginalization as it will be removed there
      // (if not keyframe)
      if (estimator_.numFrames() > size_t(parameters_.optimization.numImuFrames)) {
        deleteImuMeasurementsUntil =
            estimator_.multiFrame(estimator_.frameIdByAge(parameters_.optimization.numImuFrames))->timestamp() -
            temporal_imu_data_overlap;
      }

      marginalizationTimer.start();
      estimator_.applyMarginalizationStrategy(
          parameters_.optimization.numKeyframes, parameters_.optimization.numImuFrames, result.transferredLandmarks);
      marginalizationTimer.stop();
      afterOptimizationTimer.start();

      // now actually remove measurements
      deleteImuMeasurements(deleteImuMeasurementsUntil);

      if (stage2Quality_ && !parameters_.publishing.publishImuPropagatedState) {
        const auto started = std::chrono::steady_clock::now();
        result.stage2CovValid = estimator_.stage2StateMarginals(frame_pairs->id(), result.stage2PoseCov.data(),
                                                              result.stage2SpeedCov.data());
        result.stage2CovMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now()-started).count();
      }

      // saving optimized state and saving it in OptimizationResults struct
      {
        std::lock_guard<std::mutex> lock(lastState_mutex_);
        estimator_.get_T_WS(frame_pairs->id(), lastOptimized_T_WS_);
        estimator_.getSpeedAndBias(frame_pairs->id(), 0, lastOptimizedSpeedAndBiases_);
        lastOptimizedStateTimestamp_ = frame_pairs->timestamp();

#ifndef USE_MOCK
        if (traceVioStateEnabled()) {
          traceVioState("optimized", *frame_pairs, estimator_, lastOptimized_T_WS_, lastOptimizedSpeedAndBiases_);
        }
#endif
        // if we publish the state after each IMU propagation we do not need to publish it here.
        if (!parameters_.publishing.publishImuPropagatedState) {
          result.T_WS = lastOptimized_T_WS_;
          result.speedAndBiases = lastOptimizedSpeedAndBiases_;
          result.stamp = lastOptimizedStateTimestamp_;
          result.onlyPublishLandmarks = false;
        } else {
          result.onlyPublishLandmarks = true;
        }
        estimator_.getLandmarks(result.landmarksVector);

        repropagationNeeded_ = true;
        optimizedStartupState_.store(true);

        //*********************   Added by Sharmin*******************************************//

        // To publish the topics needed by pose-graph

        if (estimator_.isKeyframe(frame_pairs->id())) {
          // publish keyframe image, pose, and points
          if (keyframeCallback_ && !result.landmarksVector.empty()) {
            {
              std::lock_guard<std::mutex> lock(kf_f_map_mutex_);
              kf_f_map_.insert(std::make_pair(kf_index_, frame_pairs->id()));
            }

            // @Reloc: it's redundant, but reduces a lot of hassels
            PointMap lmMap;  // get a copy of landmarksMap_
            estimator_.getLandmarks(lmMap);

            const size_t CamIndexA = 0;                                 // for left camera
            cv::Mat image_l = frame_pairs->frames_[CamIndexA].image();  // image to publish

            std::vector<std::list<std::vector<double>>> kf_points;
            int num_keypoint = 0;

            for (auto cit = lmMap.begin(); cit != lmMap.end(); ++cit) {
              std::map<okvis::KeypointIdentifier, uint64_t> observations =
                  cit->second.observations;  // result.landmarksVector.at(l).observations;
              for (auto mit = observations.begin(); mit != observations.end(); ++mit) {
                if ((mit->first).frameId == frame_pairs->id()) {
                  std::list<std::vector<double>> ptList;
                  int obs_num = 0;

                  Eigen::Vector4d landmark = cit->second.point;  // 3D point to publish
                  std::vector<double> pt3d;
                  pt3d.push_back(landmark[0] / landmark[3]);
                  pt3d.push_back(landmark[1] / landmark[3]);
                  pt3d.push_back(landmark[2] / landmark[3]);
                  ptList.push_back(pt3d);

                  obs_num++;

                  cv::KeyPoint cvkeypoint;  // Associated 2D point in left image to publish
                  if (mit->first.cameraIndex != CamIndexA) continue;
                  if ((mit->first).keypointIndex >= frame_pairs->numKeypoints(CamIndexA)) continue;

                  frame_pairs->getCvKeypoint(CamIndexA, (mit->first).keypointIndex, cvkeypoint);

                  std::vector<double> pt_id_w_uv;
                  if (isnan(cvkeypoint.pt.x) || isnan(cvkeypoint.pt.y) ||
                      isnan(cvkeypoint.size))  // TODO(Sharmin): Better way to fix this?
                    continue;

                  // @Reloc
                  pt_id_w_uv.push_back(cit->first);                  // landmarkId
                  pt_id_w_uv.push_back(frame_pairs->id());           // poseId or MultiFrameId
                  pt_id_w_uv.push_back((mit->first).keypointIndex);  // keypointIdx
                  pt_id_w_uv.push_back(cit->second.quality);         // u

                  // cv::keypoint. Size 8
                  pt_id_w_uv.push_back(kf_index_);
                  pt_id_w_uv.push_back(cvkeypoint.pt.x);
                  pt_id_w_uv.push_back(cvkeypoint.pt.y);

                  pt_id_w_uv.push_back(cvkeypoint.size);
                  pt_id_w_uv.push_back(cvkeypoint.angle);
                  pt_id_w_uv.push_back(static_cast<double>(cvkeypoint.octave));
                  pt_id_w_uv.push_back(cvkeypoint.response);
                  pt_id_w_uv.push_back(static_cast<double>(cvkeypoint.class_id));

                  ptList.push_back(pt_id_w_uv);

                  obs_num++;

                  for (std::map<okvis::KeypointIdentifier, uint64_t>::iterator mMPit = observations.begin();
                       mMPit != observations.end();
                       ++mMPit) {
                    if ((mMPit->first).frameId == frame_pairs->id()) continue;

                    {
                      std::lock_guard<std::mutex> lock(kf_f_map_mutex_);
                      for (std::map<int, size_t>::iterator mKfId = kf_f_map_.begin(); mKfId != kf_f_map_.end();
                           ++mKfId) {
                        if ((mMPit->first).frameId == mKfId->second) {
                          ptList.push_back({static_cast<double>(mKfId->first)});

                          obs_num++;
                          break;
                        }
                      }
                    }
                  }
                  kf_points.push_back(ptList);

                  num_keypoint++;
                  break;
                }
              }
            }

            okvis::kinematics::Transformation T_WCa =
                lastOptimized_T_WS_ * (*parameters_.nCameraSystem.T_SC(CamIndexA));
            keyframeCallback_(lastOptimizedStateTimestamp_, image_l, T_WCa, kf_points);

            std::cout << "Keyframe Index: " << kf_index_ << std::endl;
            kf_index_++;
          }
        }

        //*********** End Added by Sharmin *******//
      }

      if (parameters_.visualization.displayImages || debugImgCallback_) {
        // fill in information that requires access to estimator.
        visualizationDataPtr = std::make_shared<VioVisualizer::VisualizationData>();
        visualizationDataPtr->observations.resize(frame_pairs->numKeypoints());
        okvis::MapPoint landmark;
        auto it = visualizationDataPtr->observations.begin();
        for (size_t camIndex = 0; camIndex < frame_pairs->numFrames(); ++camIndex) {
          for (size_t k = 0; k < frame_pairs->numKeypoints(camIndex); ++k) {
            OKVIS_ASSERT_TRUE_DBG(
                Exception, it != visualizationDataPtr->observations.end(), "Observation-vector not big enough");
            it->keypointIdx = k;
            frame_pairs->getKeypoint(camIndex, k, it->keypointMeasurement);
            frame_pairs->getKeypointSize(camIndex, k, it->keypointSize);
            it->cameraIdx = camIndex;
            it->frameId = frame_pairs->id();
            it->landmarkId = frame_pairs->landmarkId(camIndex, k);
            if (estimator_.isLandmarkAdded(it->landmarkId)) {
              estimator_.getLandmark(it->landmarkId, landmark);
              it->landmark_W = landmark.point;
              if (estimator_.isLandmarkInitialized(it->landmarkId))
                it->isInitialized = true;
              else
                it->isInitialized = false;
            } else {
              it->landmark_W =
                  Eigen::Vector4d(0, 0, 0, 0);  // set to infinity to tell visualizer that landmark is not added
            }
            ++it;
          }
        }
        visualizationDataPtr->keyFrames = estimator_.multiFrame(estimator_.currentKeyframeId());
        estimator_.get_T_WS(estimator_.currentKeyframeId(), visualizationDataPtr->T_WS_keyFrame);
      }

      optimizationDone_ = true;
    }  // unlock mutex
    optimizationNotification_.notify_all();

    if (!parameters_.publishing.publishImuPropagatedState) {
      // adding further elements to result that do not access estimator.
      for (size_t i = 0; i < parameters_.nCameraSystem.numCameras(); ++i) {
        result.vector_of_T_SCi.emplace_back(*parameters_.nCameraSystem.T_SC(i));
      }
    }
    optimizationResults_.Push(result);

    // adding further elements to visualization data that do not access estimator
    if (parameters_.visualization.displayImages || debugImgCallback_) {
      visualizationDataPtr->currentFrames = frame_pairs;
      visualizationData_.PushNonBlockingDroppingIfFull(visualizationDataPtr, 1);
    }
    afterOptimizationTimer.stop();
  }
}

// Loop that publishes the newest state and landmarks.
void ThreadedKFVio::publisherLoop() {
  for (;;) {
    // get the result data
    OptimizationResults result;
    if (optimizationResults_.PopBlocking(&result) == false) return;

    // call all user callbacks
    if (stateCallback_ && !result.onlyPublishLandmarks) stateCallback_(result.stamp, result.T_WS);

    // Modified by Sharmin
    if (stage2Quality_ && !result.onlyPublishLandmarks)
      stage2Quality_(result.stamp, result.T_WS, result.stage2PoseCov, result.stage2SpeedCov,
                    result.stage2CovValid, result.stage2CovMs);
    if (fullStateCallback_ && !result.onlyPublishLandmarks)
      fullStateCallback_(result.stamp, result.T_WS, result.speedAndBiases, result.omega_S);

    if (fullStateCallbackWithExtrinsics_ && !result.onlyPublishLandmarks)
      fullStateCallbackWithExtrinsics_(
          result.stamp, result.T_WS, result.speedAndBiases, result.omega_S, result.vector_of_T_SCi);
    if (landmarksCallback_ && !result.landmarksVector.empty())
      landmarksCallback_(result.stamp,
                         result.landmarksVector,
                         result.transferredLandmarks);  // TODO(gohlp): why two maps?
  }
}

}  // namespace okvis

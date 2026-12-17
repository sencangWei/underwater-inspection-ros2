#include "weak_prior.hpp"
#include <chrono>
namespace { thread_local double k3end30, abs30; double now30(){return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();} }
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
 *  Created on: Mar 27, 2015
 *      Author: Andreas Forster (an.forster@gmail.com)
 *    Modified: Stefan Leutenegger (s.leutenegger@imperial.ac.uk)
 *********************************************************************************/

/**
 * @file Frontend.cpp
 * @brief Source file for the Frontend class.
 * @author Andreas Forster
 * @author Stefan Leutenegger
 * @Modified by Sharmin Rahman
 * @Last Modified: 09/19/2018
 */

#include <brisk/brisk.h>
#include <glog/logging.h>

#include <okvis/Frontend.hpp>
#include <okvis/IdProvider.hpp>
#include <okvis/VioKeyframeWindowMatchingAlgorithm.hpp>
#include <okvis/ceres/ImuError.hpp>
#include <opencv2/imgproc/imgproc.hpp>

// cameras and distortions
#include <algorithm>
#include <cstdlib>
#include <memory>
#include <set>
#include <string_view>
#include <okvis/Stage2VisualConsensus.hpp>
#include <okvis/cameras/EquidistantDistortion.hpp>
#include <okvis/cameras/PinholeCamera.hpp>
#include <okvis/cameras/RadialTangentialDistortion.hpp>
#include <okvis/cameras/RadialTangentialDistortion8.hpp>
#include <vector>
// Kneip RANSAC
#include <opengv/sac/Ransac.hpp>
#include <opengv/sac_problems/absolute_pose/FrameAbsolutePoseSacProblem.hpp>
#include <opengv/sac_problems/relative_pose/FrameRelativePoseSacProblem.hpp>
#include <opengv/sac_problems/relative_pose/FrameRotationOnlySacProblem.hpp>

/// \brief okvis Main namespace of this package.
namespace okvis {
namespace { thread_local weak_prior::Support support53; }

// Constructor.
Frontend::Frontend(size_t numCameras)
    : isInitialized_(false),
      numCameras_(numCameras),
      briskDetectionOctaves_(0),
      briskDetectionThreshold_(50.0),
      briskDetectionAbsoluteThreshold_(800.0),
      briskDetectionMaximumKeypoints_(450),
      briskDescriptionRotationInvariance_(true),
      briskDescriptionScaleInvariance_(false),
      briskMatchingThreshold_(60.0),
      matcher_(std::unique_ptr<okvis::DenseMatcher>(new okvis::DenseMatcher(1))),
      keyframeInsertionOverlapThreshold_(0.6),
      keyframeInsertionMatchingRatioThreshold_(0.2) {
  // create mutexes for feature detectors and descriptor extractors
  for (size_t i = 0; i < numCameras_; ++i) {
    featureDetectorMutexes_.push_back(std::unique_ptr<std::mutex>(new std::mutex()));
  }
  initialiseBriskFeatureDetectors();
}

// Detection and descriptor extraction on a per image basis.
bool Frontend::detectAndDescribe(size_t cameraIndex,
                                 std::shared_ptr<okvis::MultiFrame> frameOut,
                                 const okvis::kinematics::Transformation& T_WC,
                                 const std::vector<cv::KeyPoint>* keypoints) {
  OKVIS_ASSERT_TRUE_DBG(Exception, cameraIndex < numCameras_, "Camera index exceeds number of cameras.");
  std::lock_guard<std::mutex> lock(*featureDetectorMutexes_[cameraIndex]);

  // check there are no keypoints here
  OKVIS_ASSERT_TRUE(Exception, keypoints == nullptr, "external keypoints currently not supported")

  frameOut->setDetector(cameraIndex, featureDetectors_[cameraIndex]);
  frameOut->setExtractor(cameraIndex, descriptorExtractors_[cameraIndex]);

  frameOut->detect(cameraIndex);

  // ExtractionDirection == gravity direction in camera frame
  Eigen::Vector3d g_in_W(0, 0, -1);
  Eigen::Vector3d extractionDirection = T_WC.inverse().C() * g_in_W;
  frameOut->describe(cameraIndex, extractionDirection);

  // set detector/extractor to nullpointer? TODO(later) or not?
  return true;
}

// Matching as well as initialization of landmarks and state.
bool Frontend::dataAssociationAndInitialization(
    okvis::Estimator& estimator,
    okvis::kinematics::Transformation& /*T_WS_propagated*/,  // TODO(sleutenegger): why is this not used here?
    const okvis::VioParameters& params,
    const std::shared_ptr<okvis::MapPointVector> /*map*/,  // TODO(sleutenegger): why is this not used here?
    std::shared_ptr<okvis::MultiFrame> framesInOut,
    bool* asKeyframe) {
  double begin30=now30(), key30=begin30, last30=begin30;
  k3end30=begin30; abs30=0;
  support53 = {};
  // match new keypoints to existing landmarks/keypoints
  // initialise new landmarks (states)
  // outlier rejection by consistency check
  // RANSAC (2D2D / 3D2D)
  // decide keyframe
  // left-right stereo match & init

  // find distortion type
  okvis::cameras::NCameraSystem::DistortionType distortionType = params.nCameraSystem.distortionType(0);
  for (size_t i = 1; i < params.nCameraSystem.numCameras(); ++i) {
    OKVIS_ASSERT_TRUE(
        Exception, distortionType == params.nCameraSystem.distortionType(i), "mixed frame types are not supported yet");
  }
  int num3dMatches = 0;

  // first frame? (did do addStates before, so 1 frame minimum in estimator)
  if (estimator.numFrames() > 1) {
    int requiredMatches = 5;

    double uncertainMatchFraction = 0;
    bool rotationOnly = false;

    // match to last keyframe
    TimerSwitchable matchKeyframesTimer("2.4.1 matchToKeyframes");
    switch (distortionType) {
      case okvis::cameras::NCameraSystem::RadialTangential: {
        num3dMatches = matchToKeyframes<VioKeyframeWindowMatchingAlgorithm<
            okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion> > >(
            estimator, params, framesInOut->id(), rotationOnly, false, &uncertainMatchFraction);
        break;
      }
      case okvis::cameras::NCameraSystem::Equidistant: {
        num3dMatches = matchToKeyframes<
            VioKeyframeWindowMatchingAlgorithm<okvis::cameras::PinholeCamera<okvis::cameras::EquidistantDistortion> > >(
            estimator, params, framesInOut->id(), rotationOnly, false, &uncertainMatchFraction);
        break;
      }
      case okvis::cameras::NCameraSystem::RadialTangential8: {
        num3dMatches = matchToKeyframes<VioKeyframeWindowMatchingAlgorithm<
            okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion8> > >(
            estimator, params, framesInOut->id(), rotationOnly, false, &uncertainMatchFraction);
        break;
      }
      default:
        OKVIS_THROW(Exception, "Unsupported distortion type.")
        break;
    }
    matchKeyframesTimer.stop(); key30=now30();
    if (!isInitialized_) {
      if (!rotationOnly) {
        isInitialized_ = true;
        LOG(INFO) << "Initialized!";
      }
    }

    if (num3dMatches <= requiredMatches) {
      LOG(WARNING) << "Tracking failure. Number of 3d2d-matches: " << num3dMatches;
    }

    // keyframe decision, at the moment only landmarks that match with keyframe are initialised
    *asKeyframe = *asKeyframe || doWeNeedANewKeyframe(estimator, framesInOut);

    // match to last frame
    TimerSwitchable matchToLastFrameTimer("2.4.2 matchToLastFrame");
    switch (distortionType) {
      case okvis::cameras::NCameraSystem::RadialTangential: {
        matchToLastFrame<VioKeyframeWindowMatchingAlgorithm<
            okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion> > >(
            estimator, params, framesInOut->id(), false);
        break;
      }
      case okvis::cameras::NCameraSystem::Equidistant: {
        matchToLastFrame<
            VioKeyframeWindowMatchingAlgorithm<okvis::cameras::PinholeCamera<okvis::cameras::EquidistantDistortion> > >(
            estimator, params, framesInOut->id(), false);
        break;
      }
      case okvis::cameras::NCameraSystem::RadialTangential8: {
        matchToLastFrame<VioKeyframeWindowMatchingAlgorithm<
            okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion8> > >(
            estimator, params, framesInOut->id(), false);

        break;
      }
      default:
        OKVIS_THROW(Exception, "Unsupported distortion type.")
        break;
    }
    matchToLastFrameTimer.stop(); last30=now30();
  } else {
    *asKeyframe = true;  // first frame needs to be keyframe
  }
  // do stereo match to get new landmarks
  TimerSwitchable matchStereoTimer("2.4.3 matchStereo");
  switch (distortionType) {
    case okvis::cameras::NCameraSystem::RadialTangential: {
      matchStereo<VioKeyframeWindowMatchingAlgorithm<
          okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion> > >(estimator, params, framesInOut);
      break;
    }
    case okvis::cameras::NCameraSystem::Equidistant: {
      matchStereo<
          VioKeyframeWindowMatchingAlgorithm<okvis::cameras::PinholeCamera<okvis::cameras::EquidistantDistortion> > >(
          estimator, params, framesInOut);
      break;
    }
    case okvis::cameras::NCameraSystem::RadialTangential8: {
      matchStereo<VioKeyframeWindowMatchingAlgorithm<
          okvis::cameras::PinholeCamera<okvis::cameras::RadialTangentialDistortion8> > >(
          estimator, params, framesInOut);
      break;
    }
    default:
      OKVIS_THROW(Exception, "Unsupported distortion type.")
      break;
  }
  matchStereoTimer.stop();
  double end30=now30();
  if (std::getenv("STAGE2_VIO_SOLVER_TRACE"))
    LOG(INFO) << "[ENTRY30] frame_ns=" << framesInOut->timestamp().toNSec()
              << " key3=" << k3end30-begin30 << " key2=" << key30-k3end30-abs30
              << " ransac=" << abs30 << " last=" << last30-key30
              << " stereo=" << end30-last30 << " total=" << end30-begin30;

  static const bool failClosedTemporal = [] {
    const auto* value = std::getenv("STAGE2_VIO_FAIL_CLOSED_TEMPORAL");
    return value && std::string_view(value) == "1";
  }();
  if (failClosedTemporal && isInitialized_ && estimator.numFrames() > 1) {
    // Stereo has cross-camera 3D/2D passes that can attach old landmarks.
    // Gate last and explicitly exclude freshly seeded stereo-only points.
    runRansac3d2d(estimator, params.nCameraSystem, framesInOut, true, true);
  }
  // Weak GP3P support is not proof that every temporal match is an outlier.
  // Score initialized historical tracks against the propagated IMU-camera pose.
  // The temporal-only adapter excludes new stereo-only landmarks.
  static const bool weakPriorGate = [] {
    const auto* value = std::getenv("STAGE2_VIO_WEAK_PRIOR_GATE");
    return value && std::string_view(value) == "1";
  }();
  if (!failClosedTemporal && weakPriorGate && isInitialized_ &&
      support53.needsCheck(stage2_visual_consensus::inheritedInlierFloor)) {
    opengv::absolute_pose::FrameNoncentralAbsoluteAdapter temporal(
        estimator, params.nCameraSystem, framesInOut, true);
    using Problem = opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem;
    Problem problem(temporal, Problem::Algorithm::GP3P);
    okvis::kinematics::Transformation predicted;
    const auto id = framesInOut->id();
    const bool poseValid = estimator.get_T_WS(id, predicted);
    const size_t count = temporal.getNumberCorrespondences();
    std::vector<double> scores;
    if (poseValid && count) {
      opengv::transformation_t model;
      model.leftCols<3>() = predicted.C();
      model.col(3) = predicted.r();
      std::vector<int> indices(count);
      for (size_t k=0; k<count; ++k) indices[k] = static_cast<int>(k);
      problem.getSelectedDistancesToModel(model, indices, scores);
    }
    size_t kept = 0, removed = 0, failed = 0;
    for (size_t k=0; k<count; ++k) {
      if (k < scores.size() && weak_prior::keep(scores[k], 9.0)) {
        ++kept;
        continue;
      }
      const auto camera = temporal.camIndex(k);
      const auto point = temporal.keypointIndex(k);
      const auto landmark = framesInOut->landmarkId(camera, point);
      if (estimator.removeObservation(landmark, id, camera, point)) {
        framesInOut->setLandmarkId(camera, point, 0);
        ++removed;
      } else {
        ++failed;
      }
    }
    LOG(INFO) << "[STAGE2_PRIOR_VISUAL_GATE] frame_ns=" << framesInOut->timestamp().toNSec()
              << " candidates=" << support53.candidates << " inliers=" << support53.inliers
              << " historical=" << count << " prior_kept=" << kept << " removed=" << removed
              << " failed=" << failed << " pose_valid=" << poseValid;
  }


  return true;
}

// Propagates pose, speeds and biases with given IMU measurements.
bool Frontend::propagation(const okvis::ImuMeasurementDeque& imuMeasurements,
                           const okvis::ImuParameters& imuParams,
                           okvis::kinematics::Transformation& T_WS_propagated,
                           okvis::SpeedAndBias& speedAndBiases,
                           const okvis::Time& t_start,
                           const okvis::Time& t_end,
                           Eigen::Matrix<double, 15, 15>* covariance,
                           Eigen::Matrix<double, 15, 15>* jacobian) const {
  if (imuMeasurements.size() < 2) {
    LOG(WARNING) << "- Skipping propagation as only one IMU measurement has been given to frontend."
                 << " Normal when starting up.";
    return 0;
  }
  int measurements_propagated = okvis::ceres::ImuError::propagation(
      imuMeasurements, imuParams, T_WS_propagated, speedAndBiases, t_start, t_end, covariance, jacobian);

  return measurements_propagated > 0;
}

// Decision whether a new frame should be keyframe or not.
bool Frontend::doWeNeedANewKeyframe(const okvis::Estimator& estimator,
                                    std::shared_ptr<okvis::MultiFrame> currentFrame) {
  // Sharmin: Modified for Scale refinement
  // if (estimator.numFrames() < 2) {
  if (estimator.numFrames() < 2 || estimator.stateCount_ < 6) {
    // just starting, so yes, we need this as a new keyframe
    return true;
  }

  if (!isInitialized_) return false;

  double overlap = 0.0;
  double ratio = 0.0;

  // go through all the frames and try to match the initialized keypoints
  for (size_t im = 0; im < currentFrame->numFrames(); ++im) {
    // get the hull of all keypoints in current frame
    std::vector<cv::Point2f> frameBPoints, frameBHull;
    std::vector<cv::Point2f> frameBMatches, frameBMatchesHull;
    std::vector<Eigen::Vector4d, Eigen::aligned_allocator<Eigen::Vector4d> > frameBLandmarks;

    const size_t numB = currentFrame->numKeypoints(im);
    frameBPoints.reserve(numB);
    frameBLandmarks.reserve(numB);
    Eigen::Vector2d keypoint;
    for (size_t k = 0; k < numB; ++k) {
      currentFrame->getKeypoint(im, k, keypoint);
      // insert it
      frameBPoints.push_back(cv::Point2f(keypoint[0], keypoint[1]));
      // also remember matches
      if (currentFrame->landmarkId(im, k) != 0) {
        frameBMatches.push_back(cv::Point2f(keypoint[0], keypoint[1]));
      }
    }

    if (frameBPoints.size() < 3) continue;
    cv::convexHull(frameBPoints, frameBHull);
    if (frameBMatches.size() < 3) continue;
    cv::convexHull(frameBMatches, frameBMatchesHull);

    // areas
    double frameBArea = cv::contourArea(frameBHull);
    double frameBMatchesArea = cv::contourArea(frameBMatchesHull);

    // overlap area
    double overlapArea = frameBMatchesArea / frameBArea;
    // matching ratio inside overlap area: count
    int pointsInFrameBMatchesArea = 0;
    if (frameBMatchesHull.size() > 2) {
      for (size_t k = 0; k < frameBPoints.size(); ++k) {
        if (cv::pointPolygonTest(frameBMatchesHull, frameBPoints[k], false) > 0) {
          pointsInFrameBMatchesArea++;
        }
      }
    }
    double matchingRatio = static_cast<double>(frameBMatches.size()) / static_cast<double>(pointsInFrameBMatchesArea);

    // calculate overlap score
    overlap = std::max(overlapArea, overlap);
    ratio = std::max(matchingRatio, ratio);
  }

  // take a decision
  if (overlap > keyframeInsertionOverlapThreshold_ && ratio > keyframeInsertionMatchingRatioThreshold_)
    return false;
  else
    return true;
}

// Match a new multiframe to existing keyframes
template <class MATCHING_ALGORITHM>
int Frontend::matchToKeyframes(okvis::Estimator& estimator,
                               const okvis::VioParameters& params,
                               const uint64_t currentFrameId,
                               bool& rotationOnly,
                               bool usePoseUncertainty,
                               double* uncertainMatchFraction,
                               bool removeOutliers) {
  rotationOnly = true;
  if (estimator.numFrames() < 2) {
    // just starting, so yes, we need this as a new keyframe
    return 0;
  }

  int retCtr = 0;
  int numUncertainMatches = 0;

  // go through all the frames and try to match the initialized keypoints
  size_t kfcounter = 0;
  for (size_t age = 1; age < estimator.numFrames(); ++age) {
    uint64_t olderFrameId = estimator.frameIdByAge(age);
    if (!estimator.isKeyframe(olderFrameId)) continue;
    for (size_t im = 0; im < params.nCameraSystem.numCameras(); ++im) {
      MATCHING_ALGORITHM matchingAlgorithm(
          estimator, MATCHING_ALGORITHM::Match3D2D, briskMatchingThreshold_, usePoseUncertainty);
      matchingAlgorithm.setFrames(olderFrameId, currentFrameId, im, im);

      // match 3D-2D
      matcher_->match<MATCHING_ALGORITHM>(matchingAlgorithm);
      retCtr += matchingAlgorithm.numMatches();
      numUncertainMatches += matchingAlgorithm.numUncertainMatches();
    }
    kfcounter++;
    if (kfcounter > 2) break;
  }

  k3end30=now30();
  kfcounter = 0;
  bool firstFrame = true;
  // Note Sharmin: age = 0 is the current frame. age is a reverse iterator over StateMap
  for (size_t age = 1; age < estimator.numFrames(); ++age) {
    uint64_t olderFrameId = estimator.frameIdByAge(age);
    if (!estimator.isKeyframe(olderFrameId)) continue;
    for (size_t im = 0; im < params.nCameraSystem.numCameras(); ++im) {
      MATCHING_ALGORITHM matchingAlgorithm(
          estimator, MATCHING_ALGORITHM::Match2D2D, briskMatchingThreshold_, usePoseUncertainty);
      matchingAlgorithm.setFrames(olderFrameId, currentFrameId, im, im);

      // match 2D-2D for initialization of new (mono-)correspondences
      matcher_->match<MATCHING_ALGORITHM>(matchingAlgorithm);
      retCtr += matchingAlgorithm.numMatches();
      numUncertainMatches += matchingAlgorithm.numUncertainMatches();
    }

    auto before30=now30();
    // remove outliers
    // only do RANSAC 3D2D with most recent KF
    if (kfcounter == 0 && isInitialized_)
      runRansac3d2d(estimator, params.nCameraSystem, estimator.multiFrame(currentFrameId), removeOutliers);

    bool rotationOnly_tmp = false;
    // do RANSAC 2D2D for initialization only
    if (!isInitialized_) {
      runRansac2d2d(estimator, params, currentFrameId, olderFrameId, true, removeOutliers, rotationOnly_tmp);
    }
    abs30+=now30()-before30;
    // Sharmin: commented for scale
    if (firstFrame) {
      rotationOnly = rotationOnly_tmp;
      firstFrame = false;
    }

    kfcounter++;
    if (kfcounter > 1) break;
  }

  // calculate fraction of safe matches
  if (uncertainMatchFraction) {
    *uncertainMatchFraction = static_cast<double>(numUncertainMatches) / static_cast<double>(retCtr);
  }

  return retCtr;
}

// Match a new multiframe to the last frame.
template <class MATCHING_ALGORITHM>
int Frontend::matchToLastFrame(okvis::Estimator& estimator,
                               const okvis::VioParameters& params,
                               const uint64_t currentFrameId,
                               bool usePoseUncertainty,
                               bool removeOutliers) {
  if (estimator.numFrames() < 2) {
    // just starting, so yes, we need this as a new keyframe
    return 0;
  }

  uint64_t lastFrameId = estimator.frameIdByAge(1);

  if (estimator.isKeyframe(lastFrameId)) {
    // already done
    return 0;
  }

  int retCtr = 0;

  for (size_t im = 0; im < params.nCameraSystem.numCameras(); ++im) {
    MATCHING_ALGORITHM matchingAlgorithm(
        estimator, MATCHING_ALGORITHM::Match3D2D, briskMatchingThreshold_, usePoseUncertainty);
    matchingAlgorithm.setFrames(lastFrameId, currentFrameId, im, im);

    // match 3D-2D
    matcher_->match<MATCHING_ALGORITHM>(matchingAlgorithm);
    retCtr += matchingAlgorithm.numMatches();
  }

  runRansac3d2d(estimator, params.nCameraSystem, estimator.multiFrame(currentFrameId), removeOutliers);

  for (size_t im = 0; im < params.nCameraSystem.numCameras(); ++im) {
    MATCHING_ALGORITHM matchingAlgorithm(
        estimator, MATCHING_ALGORITHM::Match2D2D, briskMatchingThreshold_, usePoseUncertainty);
    matchingAlgorithm.setFrames(lastFrameId, currentFrameId, im, im);

    // match 2D-2D for initialization of new (mono-)correspondences
    matcher_->match<MATCHING_ALGORITHM>(matchingAlgorithm);
    retCtr += matchingAlgorithm.numMatches();
  }

  // remove outliers
  bool rotationOnly = false;
  if (!isInitialized_)
    runRansac2d2d(estimator, params, currentFrameId, lastFrameId, false, removeOutliers, rotationOnly);

  return retCtr;
}

// Match the frames inside the multiframe to each other to initialise new landmarks.
// Sharmin: modified to add scale-refinement
template <class MATCHING_ALGORITHM>
void Frontend::matchStereo(okvis::Estimator& estimator,
                           const okvis::VioParameters& params,
                           std::shared_ptr<okvis::MultiFrame> multiFrame) {
  bool useSCM = false;  // Sharmin
  const size_t camNumber = multiFrame->numFrames();
  const uint64_t mfId = multiFrame->id();

  for (size_t im0 = 0; im0 < camNumber; im0++) {
    for (size_t im1 = im0 + 1; im1 < camNumber; im1++) {
      // first, check the possibility for overlap
      // TODO(test): implement this in the Multiframe.

      // check overlap
      if (!multiFrame->hasOverlap(im0, im1)) {
        continue;
      }

      MATCHING_ALGORITHM matchingAlgorithm(
          estimator,
          MATCHING_ALGORITHM::Match2D2D,
          briskMatchingThreshold_,
          false);  // TODO(test): make sure this is changed when switching back to uncertainty based matching
      matchingAlgorithm.setFrames(mfId, mfId, im0, im1);  // newest frame

      // match 2D-2D
      matcher_->match<MATCHING_ALGORITHM>(matchingAlgorithm);

      // match 3D-2D
      matchingAlgorithm.setMatchingType(MATCHING_ALGORITHM::Match3D2D);
      matcher_->match<MATCHING_ALGORITHM>(matchingAlgorithm);

      // match 2D-3D
      matchingAlgorithm.setFrames(mfId, mfId, im1, im0);  // newest frame
      matcher_->match<MATCHING_ALGORITHM>(matchingAlgorithm);
    }
  }

  /***********   Scale Refinement: Added by Sharmin ****************/

  bool rotationOnly_tmp = false;
  bool removeOutliers = true;
  // do RANSAC 2D2D for initialization only
  if (!isScaleRefined_ && numStatesToRefineScale_ <= 5) {
    std::cout << "Performing Ransac2d2d to refine scale." << std::endl;
    int numInliers = runRansac2d2dToRefineScale(estimator, params, mfId, mfId, true, removeOutliers, rotationOnly_tmp);
    std::cout << "ransac2d2d num_inliers: " << numInliers << std::endl;
    if (numInliers > 15) {
      std::cout << "To refine scale: num_state " << numStatesToRefineScale_ << " num_inliers: " << numInliers
                << std::endl;
      numStatesToRefineScale_ += 1;  // Sharmin
    }
  }

  if (!isScaleRefined_ && numStatesToRefineScale_ > 5) {
    int n_state = numStatesToRefineScale_ * 3 + 3 + 1;

    Eigen::MatrixXd A{n_state, n_state};
    A.setZero();
    Eigen::VectorXd b{n_state};
    b.setZero();

    for (size_t i = 0; i < ransac2d2d_R_WS.size() - 1; i++) {
      Eigen::MatrixXd tmp_A(6, 10);
      tmp_A.setZero();
      Eigen::VectorXd tmp_b(6);
      tmp_b.setZero();

      double dt = imu_interal_dt.at(i);

      tmp_A.block<3, 3>(0, 0) = -dt * Eigen::Matrix3d::Identity();
      tmp_A.block<3, 3>(0, 6) = ransac2d2d_R_WS.at(i).transpose() * dt * dt / 2 * Eigen::Matrix3d::Identity();
      tmp_A.block<3, 1>(0, 9) =
          ransac2d2d_R_WS.at(i).transpose() * (ransac2d2d_t_WC.at(i + 1) - ransac2d2d_t_WC.at(i)) / 100.0;
      tmp_b.block<3, 1>(0, 0) =
          imu_interal_deltaP.at(i) +
          ransac2d2d_R_WS.at(i).transpose() * ransac2d2d_R_WS.at(i + 1) * ransac2d2d_t_SC.at(i + 1) -
          ransac2d2d_t_SC.at(i);
      // cout << "delta_p   " << frame_j->second.pre_integration->delta_p.transpose() << endl;
      tmp_A.block<3, 3>(3, 0) = -Eigen::Matrix3d::Identity();
      tmp_A.block<3, 3>(3, 3) = ransac2d2d_R_WS.at(i).transpose() * ransac2d2d_R_WS.at(i + 1);
      tmp_A.block<3, 3>(3, 6) = ransac2d2d_R_WS.at(i).transpose() * dt * Eigen::Matrix3d::Identity();
      tmp_b.block<3, 1>(3, 0) = imu_interal_deltaV.at(i);
      // cout << "delta_v   " << frame_j->second.pre_integration->delta_v.transpose() << endl;

      Eigen::Matrix<double, 6, 6> cov_inv = Eigen::Matrix<double, 6, 6>::Zero();
      // cov.block<6, 6>(0, 0) = IMU_cov[i + 1];
      // MatrixXd cov_inv = cov.inverse();
      cov_inv.setIdentity();

      Eigen::MatrixXd r_A = tmp_A.transpose() * cov_inv * tmp_A;
      Eigen::VectorXd r_b = tmp_A.transpose() * cov_inv * tmp_b;

      A.block<6, 6>(i * 3, i * 3) += r_A.topLeftCorner<6, 6>();
      b.segment<6>(i * 3) += r_b.head<6>();

      A.bottomRightCorner<4, 4>() += r_A.bottomRightCorner<4, 4>();
      b.tail<4>() += r_b.tail<4>();

      A.block<6, 4>(i * 3, n_state - 4) += r_A.topRightCorner<6, 4>();
      A.block<4, 6>(n_state - 4, i * 3) += r_A.bottomLeftCorner<4, 6>();
    }

    A = A * 1000.0;
    b = b * 1000.0;
    Eigen::VectorXd x = A.ldlt().solve(b);
    double s = x(n_state - 1) / 100.0;

    std::cout << "================= Scale =================== " << std::endl;
    std::cout << "estimated scale: " << s << std::endl;

    isScaleRefined_ = true;
  }

  // rotationOnly = rotationOnly_tmp;

  /***********   End Scale Refinement: Added by Sharmin ****************/

  // TODO(test): for more than 2 cameras check that there were no duplications!

  // TODO(test): ensure 1-1 matching.

  // TODO(test): no RANSAC ?

  for (size_t im = 0; im < camNumber; im++) {
    const size_t ksize = multiFrame->numKeypoints(im);
    for (size_t k = 0; k < ksize; ++k) {
      if (multiFrame->landmarkId(im, k) != 0) {
        continue;  // already identified correspondence
      }
      multiFrame->setLandmarkId(im, k, okvis::IdProvider::instance().newId());
    }
  }

  // Added by Sharmin
  /*for (size_t im = 0; im < camNumber; im++) {
      const size_t ksize = multiFrame->contour_numKeypoints(im);
      for (size_t k = 0; k < ksize; ++k) {
        if (multiFrame->landmarkId(im, k) != 0) {
          continue;  // already identified correspondence
        }
        multiFrame->setLandmarkId(im, k, okvis::IdProvider::instance().newId());
      }
   }*/
  // End Added by Sharmin
}

// Perform 3D/2D RANSAC.
int Frontend::runRansac3d2d(okvis::Estimator& estimator,
                            const okvis::cameras::NCameraSystem& nCameraSystem,
                            std::shared_ptr<okvis::MultiFrame> currentFrame,
                            bool removeOutliers, bool finalTemporalGate) {
  if (estimator.numFrames() < 2) {
    // nothing to match against, we are just starting up.
    return 1;
  }

  /////////////////////
  //   KNEIP RANSAC
  /////////////////////
  int numInliers = 0;

  // absolute pose adapter for Kneip toolchain
  opengv::absolute_pose::FrameNoncentralAbsoluteAdapter adapter(estimator, nCameraSystem, currentFrame, finalTemporalGate);

  size_t numCorrespondences = adapter.getNumberCorrespondences();
  static const bool traceSupport = std::getenv("STAGE2_VISUAL_ASSOCIATION_TRACE") != nullptr;
  if (numCorrespondences < 5 && !finalTemporalGate) {
    support53 = {numCorrespondences, 0, false, true};
    if (traceSupport)
      LOG(INFO) << "[STAGE2_VISUAL_ABS] frame_ns=" << currentFrame->timestamp().toNSec()
                << " count=" << numCorrespondences << " model_inliers=0 model_valid=0";
    return numCorrespondences;
  }

  // create a RelativePoseSac problem and RANSAC
  opengv::sac::Ransac<opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem> ransac;
  std::shared_ptr<opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem> absposeproblem_ptr(
      new opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem(
          adapter, opengv::sac_problems::absolute_pose::FrameAbsolutePoseSacProblem::Algorithm::GP3P));
  ransac.sac_model_ = absposeproblem_ptr;
  ransac.threshold_ = 9;
  ransac.max_iterations_ = 50;
  // initial guess not needed...
  // run the ransac
  const bool modelValid = numCorrespondences >= 5 && ransac.computeModel(0);

  // assign transformation
  numInliers = ransac.inliers_.size();
  support53 = {numCorrespondences, static_cast<size_t>(numInliers), modelValid, true};
  if (traceSupport) {
    LOG(INFO) << "[STAGE2_VISUAL_ABS] frame_ns=" << currentFrame->timestamp().toNSec()
              << " count=" << numCorrespondences << " model_inliers=" << numInliers
              << " model_valid=" << static_cast<int>(modelValid);
  }
  if (finalTemporalGate) {
    namespace gate = stage2_visual_consensus;
    const auto frameId = currentFrame->id();
    static const bool requireBudgetCoverage = [] {
      const auto* value = std::getenv("STAGE2_VIO_RANSAC_BUDGET_GATE");
      return value && std::string_view(value) == "1";
    }();
    const auto sampleSize = static_cast<std::size_t>(absposeproblem_ptr->getSampleSize());
    const auto nominalTrials = static_cast<std::size_t>(ransac.max_iterations_);
    // Native iterations_ counts evaluated hypotheses, not skipped draw attempts.
    const auto evaluatedTrials = numCorrespondences >= 5
        ? static_cast<std::size_t>(ransac.iterations_) : 0;
    const double nominalCoverage = gate::sampleCoverage(numCorrespondences, numInliers, sampleSize, nominalTrials);
    const double evaluatedCoverage = gate::sampleCoverage(numCorrespondences, numInliers, sampleSize, evaluatedTrials);
    const bool accepted = gate::acceptsModel(modelValid, numInliers) &&
        (!requireBudgetCoverage || nominalCoverage >= ransac.probability_);
    std::set<std::pair<size_t, size_t>> acceptedKeypoints;
    if (accepted) {
      for (const auto k : ransac.inliers_)
        acceptedKeypoints.emplace(adapter.camIndex(k), adapter.keypointIndex(k));
    }

    size_t historical = 0;
    size_t removed = 0;
    size_t fresh = 0;
    for (size_t camera = 0; camera < currentFrame->numFrames(); ++camera) {
      for (size_t keypoint = 0; keypoint < currentFrame->numKeypoints(camera); ++keypoint) {
        const auto id = currentFrame->landmarkId(camera, keypoint);
        if (!id || !estimator.isLandmarkAdded(id) || !estimator.isLandmarkInitialized(id))
          continue;
        okvis::MapPoint landmark;
        if (!estimator.getLandmark(id, landmark)) continue;
        if (!gate::hasHistoricalObservation(landmark.observations, frameId)) {
          ++fresh;
          continue;
        }
        ++historical;
        if (acceptedKeypoints.count({camera, keypoint})) continue;
        if (estimator.removeObservation(id, frameId, camera, keypoint)) ++removed;
        currentFrame->setLandmarkId(camera, keypoint, 0);
      }
    }
    LOG(INFO) << "[STAGE2_TEMPORAL_VISUAL_GATE] frame_ns=" << currentFrame->timestamp().toNSec()
              << " candidates=" << numCorrespondences << " inliers=" << numInliers
              << " model_valid=" << modelValid << " accepted=" << accepted
              << " historical=" << historical << " removed=" << removed << " fresh_preserved=" << fresh
              << " budget_gate=" << requireBudgetCoverage << " draw_size=" << sampleSize
              << " nominal_trials=" << nominalTrials << " evaluated_trials=" << evaluatedTrials
              << " target_coverage=" << ransac.probability_ << " nominal_coverage=" << nominalCoverage
              << " evaluated_coverage=" << evaluatedCoverage;
    return numInliers;
  }
  if (numInliers >= static_cast<int>(stage2_visual_consensus::inheritedInlierFloor)) {
    // kick out outliers:
    std::vector<bool> inliers(numCorrespondences, false);
    for (size_t k = 0; k < ransac.inliers_.size(); ++k) {
      inliers.at(ransac.inliers_.at(k)) = true;
    }

    for (size_t k = 0; k < numCorrespondences; ++k) {
      if (!inliers[k]) {
        // get the landmark id:
        size_t camIdx = adapter.camIndex(k);
        size_t keypointIdx = adapter.keypointIndex(k);
        uint64_t lmId = currentFrame->landmarkId(camIdx, keypointIdx);

        // reset ID:
        currentFrame->setLandmarkId(camIdx, keypointIdx, 0);

        // remove observation
        if (removeOutliers) {
          estimator.removeObservation(lmId, currentFrame->id(), camIdx, keypointIdx);
        }
      }
    }
  }
  return numInliers;
}

// Added by Sharmin
// Perform 2D/2D RANSAC.
int Frontend::runRansac2d2dToRefineScale(okvis::Estimator& estimator,
                                         const okvis::VioParameters& params,
                                         uint64_t currentFrameId,
                                         uint64_t olderFrameId,
                                         bool initializePose,
                                         bool removeOutliers,
                                         bool& rotationOnly) {
  // match 2d2d
  rotationOnly = false;
  const size_t numCameras = params.nCameraSystem.numCameras();

  size_t totalInlierNumber = 0;
  bool rotation_only_success = false;
  bool rel_pose_success = false;

  // run relative RANSAC
  // for (size_t im = 0; im < numCameras; ++im) {

  // relative pose adapter for Kneip toolchain
  // Sharmin: to get relative pose in a stereo pair
  opengv::relative_pose::FrameRelativeAdapter adapter(
      estimator, params.nCameraSystem, olderFrameId, 0, currentFrameId, 1);

  size_t numCorrespondences = adapter.getNumberCorrespondences();

  if (numCorrespondences < 10)
    return 0;  // won't generate meaningful results. let's hope the few correspondences we have are all inliers!!

  // try both the rotation-only RANSAC and the relative one:

  // create a RelativePoseSac problem and RANSAC
  typedef opengv::sac_problems::relative_pose::FrameRotationOnlySacProblem FrameRotationOnlySacProblem;
  opengv::sac::Ransac<FrameRotationOnlySacProblem> rotation_only_ransac;
  std::shared_ptr<FrameRotationOnlySacProblem> rotation_only_problem_ptr(new FrameRotationOnlySacProblem(adapter));
  rotation_only_ransac.sac_model_ = rotation_only_problem_ptr;
  rotation_only_ransac.threshold_ = 9;
  rotation_only_ransac.max_iterations_ = 50;

  // run the ransac
  rotation_only_ransac.computeModel(0);

  // get quality
  int rotation_only_inliers = rotation_only_ransac.inliers_.size();
  float rotation_only_ratio = static_cast<float>(rotation_only_inliers) / static_cast<float>(numCorrespondences);

  // now the rel_pose one:
  typedef opengv::sac_problems::relative_pose::FrameRelativePoseSacProblem FrameRelativePoseSacProblem;
  opengv::sac::Ransac<FrameRelativePoseSacProblem> rel_pose_ransac;
  std::shared_ptr<FrameRelativePoseSacProblem> rel_pose_problem_ptr(
      new FrameRelativePoseSacProblem(adapter, FrameRelativePoseSacProblem::STEWENIUS));
  rel_pose_ransac.sac_model_ = rel_pose_problem_ptr;
  rel_pose_ransac.threshold_ = 9;  // (1.0 - cos(0.5/600));
  rel_pose_ransac.max_iterations_ = 50;

  // run the ransac
  rel_pose_ransac.computeModel(0);

  // assess success
  int rel_pose_inliers = rel_pose_ransac.inliers_.size();
  float rel_pose_ratio = static_cast<float>(rel_pose_inliers) / static_cast<float>(numCorrespondences);

  // decide on success and fill inliers
  std::vector<bool> inliers(numCorrespondences, false);
  if (rotation_only_ratio > rel_pose_ratio || rotation_only_ratio > 0.8) {
    if (rotation_only_inliers > 10) {
      rotation_only_success = true;
    }
    rotationOnly = true;
    totalInlierNumber += rotation_only_inliers;
    for (size_t k = 0; k < rotation_only_ransac.inliers_.size(); ++k) {
      inliers.at(rotation_only_ransac.inliers_.at(k)) = true;
    }
  } else {
    if (rel_pose_inliers > 10) {
      rel_pose_success = true;
    }
    totalInlierNumber += rel_pose_inliers;
    for (size_t k = 0; k < rel_pose_ransac.inliers_.size(); ++k) {
      inliers.at(rel_pose_ransac.inliers_.at(k)) = true;
    }
  }

  // failure?
  if (!rel_pose_success) {
    return 0;
  }

  // Sharmin: No need to kick out outliers!
  // Sharmin: This matching/ransac only for computing scale. This is not added/removed from estimator

  // initialize pose if necessary
  if (initializePose && !isInitialized_) {
    if (rel_pose_success) LOG(INFO) << "Refining scale from 2D-2D RANSAC";

    Eigen::Matrix4d T_C1C2_mat = Eigen::Matrix4d::Identity();

    okvis::kinematics::Transformation T_SCA, T_WSA, T_SC0, T_WS0;
    uint64_t idA = olderFrameId;  // idA, id0 same
    uint64_t id0 = currentFrameId;
    estimator.getCameraSensorStates(idA, 0, T_SCA);  // Sharmin: camIndex = 0
    estimator.get_T_WS(idA, T_WSA);
    estimator.getCameraSensorStates(id0, 1, T_SC0);  // Sharmin: camIndex = 1
    estimator.get_T_WS(id0, T_WS0);
    if (rel_pose_success) {
      // update pose
      // if the IMU is used, this will be quickly optimized to the correct scale. Hopefully.
      T_C1C2_mat.topLeftCorner<3, 4>() = rel_pose_ransac.model_coefficients_;

      // initialize with projected length according to motion prior.

      // CA==C1, C0==C2
      okvis::kinematics::Transformation T_C1C2 = T_SCA.inverse() * T_WSA.inverse() * T_WS0 * T_SC0;
      T_C1C2_mat.topRightCorner<3, 1>() =
          T_C1C2_mat.topRightCorner<3, 1>() *
          std::max(0.0, static_cast<double>(T_C1C2_mat.topRightCorner<3, 1>().transpose() * T_C1C2.r()));
    }
    okvis::kinematics::Transformation T_WS_ransac2d2d =
        T_WSA * T_SCA * okvis::kinematics::Transformation(T_C1C2_mat) * T_SC0.inverse();
    ransac2d2d_R_WS.push_back(T_WS_ransac2d2d.q().toRotationMatrix());

    okvis::kinematics::Transformation T_WCA_ransac = T_WS_ransac2d2d * T_SCA;
    ransac2d2d_t_WC.push_back(T_WCA_ransac.r());

    okvis::kinematics::Transformation T_SCA_ransac =
        T_SCA * okvis::kinematics::Transformation(T_C1C2_mat) * T_SC0.inverse() * T_SCA;
    ransac2d2d_t_SC.push_back(T_SCA_ransac.r());

    Eigen::Vector3d del_p, del_v;
    double del_t;
    // estimator.getImuPreIntegral(idA, del_p, del_v, del_t);
    // imu_interal_deltaP.push_back(del_p);
    // imu_interal_deltaV.push_back(del_v);
    // imu_interal_dt.push_back(del_t);

    // set.
    // TODO(Sharmin)
    // estimator.set_T_WS(
    //    id0, T_WS_ransac2d2d);
  }
  //}

  if (rel_pose_success) {
    return totalInlierNumber;
  } else {
    // rotationOnly = true;  // hack...
    return -1;
  }

  return 0;
}

// Perform 2D/2D RANSAC.
int Frontend::runRansac2d2d(okvis::Estimator& estimator,
                            const okvis::VioParameters& params,
                            uint64_t currentFrameId,
                            uint64_t olderFrameId,
                            bool initializePose,
                            bool removeOutliers,
                            bool& rotationOnly) {
  // match 2d2d
  rotationOnly = false;
  const size_t numCameras = params.nCameraSystem.numCameras();

  size_t totalInlierNumber = 0;
  bool rotation_only_success = false;
  bool rel_pose_success = false;
  const auto enabled = [](const char* name) {
    const char* value = std::getenv(name);
    return value && value[0]=='1' && value[1]=='\0';
  };
  static const bool preserveRotationOnlyTranslation = enabled("STAGE2_VIO_PRESERVE_ROTATION_ONLY_TRANSLATION");
  static const bool traceRotationOnlyTranslation = enabled("STAGE2_VIO_STATE_TRACE");
  unsigned rotationOnlyUpdateCount = 0;

  // run relative RANSAC
  for (size_t im = 0; im < numCameras; ++im) {
    // relative pose adapter for Kneip toolchain
    opengv::relative_pose::FrameRelativeAdapter adapter(
        estimator, params.nCameraSystem, olderFrameId, im, currentFrameId, im);

    size_t numCorrespondences = adapter.getNumberCorrespondences();

    if (numCorrespondences < 10)
      continue;  // won't generate meaningful results. let's hope the few correspondences we have are all inliers!!

    // try both the rotation-only RANSAC and the relative one:

    // create a RelativePoseSac problem and RANSAC
    typedef opengv::sac_problems::relative_pose::FrameRotationOnlySacProblem FrameRotationOnlySacProblem;
    opengv::sac::Ransac<FrameRotationOnlySacProblem> rotation_only_ransac;
    std::shared_ptr<FrameRotationOnlySacProblem> rotation_only_problem_ptr(new FrameRotationOnlySacProblem(adapter));
    rotation_only_ransac.sac_model_ = rotation_only_problem_ptr;
    rotation_only_ransac.threshold_ = 9;
    rotation_only_ransac.max_iterations_ = 50;

    // run the ransac
    rotation_only_ransac.computeModel(0);

    // get quality
    int rotation_only_inliers = rotation_only_ransac.inliers_.size();
    float rotation_only_ratio = static_cast<float>(rotation_only_inliers) / static_cast<float>(numCorrespondences);

    // now the rel_pose one:
    typedef opengv::sac_problems::relative_pose::FrameRelativePoseSacProblem FrameRelativePoseSacProblem;
    opengv::sac::Ransac<FrameRelativePoseSacProblem> rel_pose_ransac;
    std::shared_ptr<FrameRelativePoseSacProblem> rel_pose_problem_ptr(
        new FrameRelativePoseSacProblem(adapter, FrameRelativePoseSacProblem::STEWENIUS));
    rel_pose_ransac.sac_model_ = rel_pose_problem_ptr;
    rel_pose_ransac.threshold_ = 9;  // (1.0 - cos(0.5/600));
    rel_pose_ransac.max_iterations_ = 50;

    // run the ransac
    rel_pose_ransac.computeModel(0);

    // assess success
    int rel_pose_inliers = rel_pose_ransac.inliers_.size();
    float rel_pose_ratio = static_cast<float>(rel_pose_inliers) / static_cast<float>(numCorrespondences);

    // decide on success and fill inliers
    std::vector<bool> inliers(numCorrespondences, false);
    if (rotation_only_ratio > rel_pose_ratio || rotation_only_ratio > 0.8) {
      if (rotation_only_inliers > 10) {
        rotation_only_success = true;
      }
      rotationOnly = true;
      totalInlierNumber += rotation_only_inliers;
      for (size_t k = 0; k < rotation_only_ransac.inliers_.size(); ++k) {
        inliers.at(rotation_only_ransac.inliers_.at(k)) = true;
      }
    } else {
      if (rel_pose_inliers > 10) {
        rel_pose_success = true;
      }
      totalInlierNumber += rel_pose_inliers;
      for (size_t k = 0; k < rel_pose_ransac.inliers_.size(); ++k) {
        inliers.at(rel_pose_ransac.inliers_.at(k)) = true;
      }
    }

    // failure?
    if (!rotation_only_success && !rel_pose_success) {
      continue;
    }

    // otherwise: kick out outliers!
    std::shared_ptr<okvis::MultiFrame> multiFrame = estimator.multiFrame(currentFrameId);

    for (size_t k = 0; k < numCorrespondences; ++k) {
      if (!inliers[k]) {
        // RANSAC indices refer to the packed matches, not the camera's keypoints.
        const size_t idxB = adapter.getMatchKeypointIdxB(k);
        uint64_t lmId = multiFrame->landmarkId(im, idxB);
        // reset ID:
        multiFrame->setLandmarkId(im, idxB, 0);
        // remove observation
        if (removeOutliers) {
          if (lmId != 0 && estimator.isLandmarkAdded(lmId)) {
            estimator.removeObservation(lmId, currentFrameId, im, idxB);
          }
        }
      }
    }

    // initialize pose if necessary
    if (initializePose && !isInitialized_) {
      if (rel_pose_success)
        LOG(INFO) << "Initializing pose from 2D-2D RANSAC";
      else
        LOG(INFO) << "Initializing pose from 2D-2D RANSAC: orientation only";

      Eigen::Matrix4d T_C1C2_mat = Eigen::Matrix4d::Identity();

      okvis::kinematics::Transformation T_SCA, T_WSA, T_SC0, T_WS0;
      uint64_t idA = olderFrameId;
      uint64_t id0 = currentFrameId;
      estimator.getCameraSensorStates(idA, im, T_SCA);
      estimator.get_T_WS(idA, T_WSA);
      estimator.getCameraSensorStates(id0, im, T_SC0);
      estimator.get_T_WS(id0, T_WS0);
      if (rel_pose_success) {
        // update pose
        // if the IMU is used, this will be quickly optimized to the correct scale. Hopefully.
        T_C1C2_mat.topLeftCorner<3, 4>() = rel_pose_ransac.model_coefficients_;

        // initialize with projected length according to motion prior.

        okvis::kinematics::Transformation T_C1C2 = T_SCA.inverse() * T_WSA.inverse() * T_WS0 * T_SC0;
        T_C1C2_mat.topRightCorner<3, 1>() =
            T_C1C2_mat.topRightCorner<3, 1>() *
            std::max(0.0, static_cast<double>(T_C1C2_mat.topRightCorner<3, 1>().transpose() * T_C1C2.r()));
      } else {
        // rotation only assigned...
        T_C1C2_mat.topLeftCorner<3, 3>() = rotation_only_ransac.model_coefficients_;
      }

      auto candidate = T_WSA * T_SCA * okvis::kinematics::Transformation(T_C1C2_mat) * T_SC0.inverse();
      const Eigen::Vector3d legacy_delta = candidate.r() - T_WS0.r();
      if (!rel_pose_success && preserveRotationOnlyTranslation) {
        // Rotation-only correspondences carry no translation measurement.
        // Preserve the position of the body (not the camera centre, which
        // differs by the stereo lever arm). Don't alter the full relative case.
        const Eigen::Quaterniond orientation = candidate.q();
        candidate.set(T_WS0.r(), orientation);
      }
      estimator.set_T_WS(id0, candidate);
      if (!rel_pose_success && traceRotationOnlyTranslation) {
        const auto applied_delta = candidate.r() - T_WS0.r();
        LOG(INFO) << "[STAGE2_VIO_ROTATION_ONLY_POSE] frame_ns=" << multiFrame->timestamp().toNSec()
                  << " reference_frame_id=" << olderFrameId << " camera_index=" << im
                  << " update_count_for_reference=" << ++rotationOnlyUpdateCount
                  << " preserve=" << preserveRotationOnlyTranslation
                  << " legacy_dx=" << legacy_delta.x() << " legacy_dy=" << legacy_delta.y()
                  << " legacy_dz=" << legacy_delta.z() << " legacy_delta_m=" << legacy_delta.norm()
                  << " applied_dx=" << applied_delta.x() << " applied_dy=" << applied_delta.y()
                  << " applied_dz=" << applied_delta.z() << " applied_delta_m=" << applied_delta.norm();
      }
    }
  }

  if (rel_pose_success || rotation_only_success) {
    return totalInlierNumber;
  } else {
    rotationOnly = true;  // hack...
    return -1;
  }

  return 0;
}

// (re)instantiates feature detectors and descriptor extractors. Used after settings changed or at startup.
void Frontend::initialiseBriskFeatureDetectors() {
  for (auto it = featureDetectorMutexes_.begin(); it != featureDetectorMutexes_.end(); ++it) {
    (*it)->lock();
  }
  featureDetectors_.clear();
  descriptorExtractors_.clear();
  for (size_t i = 0; i < numCameras_; ++i) {
    featureDetectors_.push_back(std::shared_ptr<cv::FeatureDetector>(
#ifdef __ARM_NEON__
        new cv::GridAdaptedFeatureDetector(new cv::FastFeatureDetector(briskDetectionThreshold_),
                                           briskDetectionMaximumKeypoints_,
                                           7,
                                           4)));  // from config file, except the 7x4...
#else
        new brisk::ScaleSpaceFeatureDetector<brisk::HarrisScoreCalculator>(briskDetectionThreshold_,
                                                                           briskDetectionOctaves_,
                                                                           briskDetectionAbsoluteThreshold_,
                                                                           briskDetectionMaximumKeypoints_)));
    std::cout << "briskDetectionThreshold_: " << briskDetectionThreshold_ << std::endl;
    std::cout << "briskDetectionOctaves_: " << briskDetectionOctaves_ << std::endl;
    std::cout << "briskDetectionAbsoluteThreshold_: " << briskDetectionAbsoluteThreshold_ << std::endl;
    std::cout << "briskDetectionMaximumKeypoints_: " << briskDetectionMaximumKeypoints_ << std::endl;
#endif
    descriptorExtractors_.push_back(std::shared_ptr<cv::DescriptorExtractor>(
        new brisk::BriskDescriptorExtractor(briskDescriptionRotationInvariance_, briskDescriptionScaleInvariance_)));
  }
  for (auto it = featureDetectorMutexes_.begin(); it != featureDetectorMutexes_.end(); ++it) {
    (*it)->unlock();
  }
}

}  // namespace okvis

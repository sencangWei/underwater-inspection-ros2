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

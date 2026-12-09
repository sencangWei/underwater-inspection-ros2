// Offline-only delayed two-anchor update. Caller holds estimator_mutex_ across insertion and solve.
std::function<void()> Estimator::stage2RelativeHorizontal(
    const stage2_relative::Measurement& m, std::uint64_t frameNs, bool enabled) {
  auto reject = [&](const char* reason) -> std::function<void()> {
    LOG(WARNING) << "[STAGE2_RELATIVE_XY_REJECT] reference_ns=" << m.referenceNs
                 << " moving_ns=" << m.movingNs << " available_ns=" << m.availableNs
                 << " frame_ns=" << frameNs << " reason=" << reason;
    return {};
  };
  if (frameNs < m.availableNs) return reject("before_input_available");
  using LivePose = std::pair<std::uint64_t,std::uint64_t>;  // source time, state id
  std::vector<LivePose> active;
  for (const auto& entry : statesMap_) {
    const auto &state = entry.second;
    const std::uint64_t stamp = state.timestamp.toNSec();
    // Never fall back to long-spaced keyframes or a future state.
    if (stamp <= frameNs && isInImuWindow(entry.first)) active.emplace_back(stamp,entry.first);
  }
  std::sort(active.begin(),active.end());
  for (std::size_t i=1; i<active.size(); ++i)
    if (active[i-1].first == active[i].first) return reject("ambiguous_duplicate_state_stamp");
  using Bracket = std::array<LivePose,2>;
  auto findBracket = [&](std::uint64_t stamp, Bracket& out) {
    auto hi = std::lower_bound(active.begin(),active.end(), LivePose(stamp,0));
    if (hi == active.end()) return false;
    if (hi == active.begin()) {
      if (hi->first != stamp || std::next(hi) == active.end()) return false;
      ++hi;  // exact earliest state uses alpha=0; no extrapolation is performed
    }
    const auto lo = std::prev(hi);
    if (hi->first <= lo->first || hi->first-lo->first > stage2_relative::maximumBracketNs) return false;
    out = {*lo,*hi};
    return true;
  };
  Bracket r{}, s{};
  if (!findBracket(m.referenceNs,r) || !findBracket(m.movingNs,s)) return reject("missing_live_bounded_bracket");
  if (r.back().first >= s.front().first) return reject("overlapping_pose_blocks_not_supported");
  const double u = double(m.referenceNs-r.front().first)/double(r.back().first-r.front().first);
  const double v = double(m.movingNs-s.front().first)/double(s.back().first-s.front().first);
  std::vector<std::shared_ptr<ceres::ParameterBlock>> blocks(4);
  const std::array<LivePose,4> poses{r[0],r[1],s[0],s[1]};
  for (std::size_t i=0; i<poses.size(); ++i)
    if (!getGlobalStateParameterBlockPtr(poses[i].second, GlobalStates::T_WS, blocks[i]))
      return reject("pose_missing_before_add");
  auto error = std::make_shared<ceres::RelativeHorizontalError>(u,v,m.x,m.y,1.0/stage2_relative::sigmaMeters);
  auto residual = [blocks,error](double* value) {
    std::array<const double*,4> args{};
    for (std::size_t i=0; i<args.size(); ++i) args[i]=blocks[i]->parameters();
    return error->Evaluate(args.data(),value,nullptr);
  };
  double before[2];
  if (!residual(before)) return reject("invalid_reference_heading_or_pose");
  if (enabled && !mapPtr_->addResidualBlock(error,huberLossFunctionPtr_.get(),blocks))
    return reject("add_residual_failed");
  std::ostringstream detail;
  detail << std::setprecision(17)
         << " reference_ns=" << m.referenceNs << " moving_ns=" << m.movingNs
         << " available_ns=" << m.availableNs << " frame_ns=" << frameNs
         << " ref_lo_ns=" << r[0].first << " ref_hi_ns=" << r[1].first
         << " moving_lo_ns=" << s[0].first << " moving_hi_ns=" << s[1].first
         << " source_first_ns=" << m.supportFirstNs << " source_last_ns=" << m.supportLastNs
         << " dx_m=" << m.x << " dy_m=" << m.y << " sigma_m=" << stage2_relative::sigmaMeters;
  if (enabled) LOG(INFO) << "[STAGE2_RELATIVE_XY_FACTOR]" << detail.str();
  return [residual, details=detail.str(), enabled, m]() {
    double after[2];
    if (!residual(after)) {
      LOG(WARNING) << "[STAGE2_RELATIVE_XY_POST_INVALID]" << details;
      return;
    }
    LOG(INFO) << (enabled ? "[STAGE2_RELATIVE_XY_POST]" : "[STAGE2_RELATIVE_XY_PROBE]") << details
              << std::setprecision(17)
              << " predicted_x_m=" << m.x+after[0]*stage2_relative::sigmaMeters
              << " predicted_y_m=" << m.y+after[1]*stage2_relative::sigmaMeters;
  };
}

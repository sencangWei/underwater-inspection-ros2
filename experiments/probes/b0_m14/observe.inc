  // Isolated diagnostic build. Evaluate only direct, stateless observations.
  // Do not call IMU, marginalization or other cached residuals a second time.
  auto observe = [&](const char* phase) {
    if (statesMap_.empty()) return;
    const auto& st = statesMap_.rbegin()->second;
    const auto sid = st.sensors.at(SensorStates::Imu).at(0).at(ImuSensorStates::SpeedAndBias).id;
    const double* pose = mapPtr_->parameterBlockPtr(st.id)->parameters();
    const double* speed = mapPtr_->parameterBlockPtr(sid)->parameters();
    struct Group { int n = 0; double cost = 0; };
    Group near, far, depth, sonar;
    int skipped = 0;
    for (const auto& spec : mapPtr_->residuals(st.id)) {
      const auto& err = spec.errorInterfacePtr;
      const auto name = err->typeInfo();
      if (name != "ReprojectionError" && name != "DepthAtTime" && name != "B0SonarPlane") continue;
      const auto blocks = mapPtr_->parameters(spec.residualBlockId);
      std::vector<const double*> p;
      for (const auto& b : blocks) p.push_back(b.second->parameters());
      Group* group = name == "DepthAtTime" ? &depth : &sonar;
      if (name == "ReprojectionError") {
        if (p.size() != 3 || std::abs(p[1][3]) <= 1.e-8) { ++skipped; continue; }
        const Eigen::Map<const Eigen::Vector3d> xyz(p[1]), origin(p[0]), rel(p[2]);
        const Eigen::Map<const Eigen::Quaterniond> q(p[0]+3), cam(p[2]+3);
        const Eigen::Vector3d v = cam.conjugate() *
            (q.conjugate() * (xyz / p[1][3] - origin) - rel);
        if (!v.allFinite() || v.z() < .2) { ++skipped; continue; }
        group = v.norm() > 4. ? &far : &near;
      }
      double r[2] = {};
      if (err->residualDim() > 2 ||
          !err->EvaluateWithMinimalJacobians(p.data(), r, nullptr, nullptr)) { ++skipped; continue; }
      double sq = r[0]*r[0]+r[1]*r[1];
      if (!std::isfinite(sq)) { ++skipped; continue; }
      if (spec.lossFunctionPtr) {
        double rho[3];
        spec.lossFunctionPtr->Evaluate(sq, rho);
        sq = rho[0];
      }
      group->cost += .5*sq;
      ++group->n;
    }
    std::fprintf(stderr, "[M14_OBS] %llu %s %.12g %.12g %.12g %.12g %.12g %.12g "
                 "%.12g %.12g %.12g %d %.12g %d %.12g %d %.12g %d %.12g %d\n",
                 static_cast<unsigned long long>(st.timestamp.toNSec()), phase,
                 pose[0],pose[1],pose[2],speed[0],speed[1],speed[2],speed[3],speed[4],speed[5],
                 near.n,near.cost,far.n,far.cost,depth.n,depth.cost,sonar.n,sonar.cost,skipped);
  };
  observe("pre");
  mapPtr_->solve();
  observe("post");

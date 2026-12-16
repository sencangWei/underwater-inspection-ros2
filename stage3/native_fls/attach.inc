  if (b0fls::enabled()) {
    // One estimator per process. Use a frozen reference only in the B0 plane trial.
    static b0fls::History history;
    static b0fls::Orbit orbit;
    static const bool useOrbit=[] {
      const char* mode=std::getenv("B0_FLS_ORBIT");
      return mode && std::string(mode)=="1";
    }();
    static b0fls::Plane plane;
    static const bool fixed=[] {
      const char* mode=std::getenv("B0_FLS_PLANE");
      return mode && std::string(mode)=="1";
    }();
    static Eigen::Vector3d normal;
    if (!havePreviousState) {
      normal=T_WS.C().col(0);
      normal.z()=0;
      normal.normalize();
      history.clear();
      orbit=b0fls::Orbit{};
      plane=b0fls::Plane{};
    } else {
      const auto prev=std::next(statesMap_.rbegin());
      const uint64_t t=prev->second.timestamp.toNSec();
      auto ping=b0fls::take(t,stampNs);
      const auto current=mapPtr_->parameterBlockPtr(prev->second.id);
      Eigen::Map<const Eigen::Quaterniond> q(current->parameters()+3);
      const auto R=q.toRotationMatrix();
      // Gate horizontal heading separately from roll and pitch.
      const double horizontal=R.col(0).head<2>().norm();
      const bool facing=R(2,2)<=-.999 && R.col(0).dot(normal)>=.99985*horizontal;
      const b0fls::Sample* surface=nullptr;
      b0fls::Anchor ref{};
      if (useOrbit) {
        const bool learning=orbit.cylinder().radius==0;
        const bool accepted=orbit.observe(t,ping.distance,current->parameters());
        const auto& model=orbit.cylinder();
        if(learning && model.radius>0) {
          LOG(INFO) << "[B0_ORBIT_FIT] frame_ns=" << stampNs << " end_ns=" << t
                    << " sectors=" << orbit.coverage() << " cx=" << model.center.x()
                    << " cy=" << model.center.y() << " radius=" << model.radius;
        }
        if(accepted) {
          static const bool adaptive=[] {
            const char* mode=std::getenv("B0_FLS_ADAPTIVE");
            return mode && std::string(mode)=="1";
          }();
          static const double fixedSigma=[] {
            const char* value=std::getenv("B0_FLS_FIXED_UM");
            if (!value) return .012;
            const int um=std::stoi(value);
            CHECK_GE(um,4000);
            CHECK_LE(um,24000);
            return um / 1e6;
          }();
          const double sigma=adaptive ? orbit.noise() : fixedSigma;
          auto cost=std::make_shared<b0fls::RadialError>(model,ping.distance,sigma);
          const double* params[]={current->parameters()};
          double residual=0;
          static ::ceres::HuberLoss robust(1.5);
          if(!cost->Evaluate(params,&residual,nullptr) ||
             !mapPtr_->addResidualBlock(cost,&robust,current)) return false;
          LOG(INFO) << "[B0_ORBIT_FACTOR] frame_ns=" << stampNs << " end_ns=" << t
                    << " p0=" << ping.before.ns << " p1=" << ping.after.ns
                    << " distance=" << ping.distance << " sigma_m=" << sigma << " initial_sigma=" << residual;
        }
      } else if (fixed) {
        surface=plane.observe(t,ping,current->parameters(),normal,facing);
        if(surface) ref={0,surface->ns,surface->ping};
      } else {
        ref=history.match({prev->second.id,t,ping},facing,
            [&](uint64_t id){return statesMap_.count(id)>0;});
      }
      if (ref.ping.distance) {
        const auto first=ref.ping;
        const auto saved=ref.ns;
        static ::ceres::HuberLoss loss(1.5);
        double res=0;
        bool added=false;
        if (surface) {
          auto cost=std::make_shared<b0fls::FrontPlane>(normal,*surface,ping.distance);
          const double* params[]={current->parameters()};
          if(cost->Evaluate(params,&res,nullptr) && std::abs(res)<12.) {
            if(!mapPtr_->addResidualBlock(cost,&loss,current)) return false;
            added=true;
          }
        } else {
          auto old=mapPtr_->parameterBlockPtr(ref.id);
          auto cost=std::make_shared<b0fls::FrontDelta>(normal,first.distance,ping.distance);
          const double* params[]={old->parameters(),current->parameters()};
          if(std::abs(first.distance-ping.distance)<.02+.06*((t-saved)*1e-9) &&
             cost->Evaluate(params,&res,nullptr) && std::abs(res)<4.) {
            if(!mapPtr_->addResidualBlock(cost,&loss,old,current)) return false;
            added=true;
          }
        }
        if(added) {
          LOG(INFO) << "[B0_FLS_FACTOR] frame_ns=" << stampNs << " anchor_ns=" << saved
                    << " end_ns=" << t << " p0=" << first.before.ns << " p1=" << first.after.ns
                    << " p2=" << ping.before.ns << " p3=" << ping.after.ns
                    << " delta_m=" << first.distance-ping.distance << " initial_sigma=" << res;
        }
      }
    }
  }

"""Build an isolated acoustic-factor Ceres attribution probe from the frozen stage 2 estimator."""

import argparse
import difflib
from hashlib import sha256
import json
from pathlib import Path
import shlex
import shutil
import subprocess
import time


ROOT = Path(__file__).resolve().parents[1]
OVERLAY = ROOT / '.local/stage2-svin2-acceptance'
CERES = Path('okvis/okvis_ceres')
LIBRARY = CERES / 'libokvis_ceres.a'
BASELINE_HASH = 'ef877ba7b2326ae3f80c5ffbb55509f3ea8b3a4c67ed5214736715b93b41efa2'
MODE_ENV = 'STAGE2_RELATIVE_XY_ATTRIBUTION'


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def candidate_source(original):
    def replace(old, new):
        nonlocal original
        if original.count(old) != 1:
            raise ValueError(f'frozen relative factor anchor changed: {old[:60]!r}')
        original = original.replace(old, new)
    replace('namespace {\n// Interpolate', r'''namespace {
// Forming a pointer to the protected base member is legal here and does not
// require casting the actual Map object to a different dynamic type.
struct Stage2ReadOnlyMapProbe : ceres::Map {
  static const ::ceres::Problem& problem(const ceres::Map& map) {
    return *(map.*&Stage2ReadOnlyMapProbe::problem_);
  }
};

void stage2AuditCeres(
    const char* phase, const ceres::Map& map, ::ceres::ResidualBlockId id,
    const std::vector<std::shared_ptr<ceres::ParameterBlock>>& blocks,
    const ceres::RelativeHorizontalError& error, const std::string& detail,
    std::uint64_t oldestImuNs, std::size_t activeImuCount) {
  const auto& problem = Stage2ReadOnlyMapProbe::problem(map);
  std::array<const double*,4> addr{};
  std::array<double*,4> jac{}, native{};
  std::array<std::array<double,14>,4> storage{}, nativeStorage{};
  std::array<int,4> has{}, constant{}, fixed{}, tangent{};
  std::array<double,4> norm{}, nativeNorm{};
  bool allPresent = true;
  for (std::size_t i=0;i<4;++i) {
    addr[i]=blocks[i]->parameters();
    has[i]=problem.HasParameterBlock(addr[i]);
    fixed[i]=blocks[i]->fixed();
    allPresent = allPresent && has[i];
    if (has[i]) {
      constant[i]=problem.IsParameterBlockConstant(addr[i]);
      tangent[i]=problem.ParameterBlockTangentSize(addr[i]);
      if (!constant[i] && tangent[i]==6) jac[i]=storage[i].data();
    } else {
      constant[i]=-1;
    }
    native[i]=nativeStorage[i].data();
  }
  double cost=0., residual[2], nativeResidual[2];
  std::vector<::ceres::ResidualBlockId> connected;
  if (has[0]) problem.GetResidualBlocksForParameterBlock(addr[0],&connected);
  const bool registered=std::find(connected.begin(),connected.end(),id)!=connected.end();
  const bool ok=allPresent && registered && problem.EvaluateResidualBlock(id,true,&cost,residual,jac.data());
  const bool nativeOk=error.EvaluateWithMinimalJacobians(addr.data(),nativeResidual,nullptr,native.data());
  for (std::size_t i=0;i<4;++i) {
    // X/Y manifold columns (both residual rows), -1 if unavailable.
    norm[i]=ok && jac[i] ? std::hypot(std::hypot(jac[i][0],jac[i][1]),
                                      std::hypot(jac[i][6],jac[i][7])) : -1.;
    nativeNorm[i]=nativeOk ? std::hypot(std::hypot(native[i][0],native[i][1]),
                                       std::hypot(native[i][6],native[i][7])) : -1.;
  }
  std::ostringstream line;
  line << std::setprecision(17) << " phase=" << phase << detail
       << " oldest_imu_ns=" << oldestImuNs << " active_imu_count=" << activeImuCount
       << " residual_is_in_problem=" << registered
       << " evaluate_ok=" << ok << " native_evaluate_ok=" << nativeOk;
  if (nativeOk) line << " unweighted_error_x_m=" << nativeResidual[0]*stage2_relative::sigmaMeters
                     << " unweighted_error_y_m=" << nativeResidual[1]*stage2_relative::sigmaMeters;
  auto put = [&line](const char* key, const auto& values) {
    line << ' ' << key << '=';
    for (std::size_t i=0;i<4;++i) {
      if (i) line << ',';
      line << values[i];
    }
  };
  put("has",has);
  put("constant",constant);
  put("fixed",fixed);
  put("tangent_dim",tangent);
  put("jac_xy_norm",norm);
  put("native_xy_norm",nativeNorm);
  if (ok) line << " robust_cost=" << cost;
  if (std::string_view(phase)=="post") {
    const auto& s=map.summary;
    line << " good=" << s.num_successful_steps << " bad=" << s.num_unsuccessful_steps
         << " termination=" << static_cast<int>(s.termination_type)
         << " solve_initial=" << s.initial_cost << " solve_final=" << s.final_cost;
    if (!s.iterations.empty()) {
      const auto& last=s.iterations.back();
      line << " last_step_valid=" << last.step_is_valid << " last_step_success=" << last.step_is_successful
           << " last_gradient_inf=" << last.gradient_max_norm << " last_radius=" << last.trust_region_radius
           << " last_step_norm=" << last.step_norm << " last_cost_change=" << last.cost_change;
    }
  }
  LOG(INFO) << "[STAGE2_RELATIVE_XY_CERES]" << line.str();
}

// Interpolate''')
    replace('''  if (enabled && !mapPtr_->addResidualBlock(error,huberLossFunctionPtr_.get(),blocks))
    return reject("add_residual_failed");''', '''  ::ceres::ResidualBlockId id=nullptr;
  if (enabled) {
    id=mapPtr_->addResidualBlock(error,huberLossFunctionPtr_.get(),blocks);
    if (!id) return reject("add_residual_failed");
  }''')
    replace('''  return [residual, details=detail.str(), enabled, m]() {
    double after[2];''', '''  const char* auditEnv=std::getenv("STAGE2_RELATIVE_XY_ATTRIBUTION");
  const bool audit=enabled && stage2_relative::streamRequested() && auditEnv && std::string_view(auditEnv)=="1";
  const auto oldestImuNs=active.front().first;
  const auto activeImuCount=active.size();
  if (audit) stage2AuditCeres("pre",*mapPtr_,id,blocks,*error,detail.str()+" reference_age_ns="+std::to_string(frameNs-m.referenceNs),oldestImuNs,activeImuCount);
  return [this, residual, details=detail.str(), enabled, m, audit, id, blocks, error, oldestImuNs, activeImuCount, frameNs]() {
    if (audit) stage2AuditCeres("post",*mapPtr_,id,blocks,*error,details+" reference_age_ns="+std::to_string(frameNs-m.referenceNs),oldestImuNs,activeImuCount);
    double after[2];''')
    return original

def candidate_groups(original):
    start = '''// Interpolate only the two endpoints. Keeping the original IMU knots inside the'''
    fn = r'''// Evaluate the current robust objective at a few parameter copies. No
// solve, graph edits, or writes to the real parameter arrays occur here.
// Pose/velocity perturbations leave the IMU biases and rotations unchanged.
struct Stage2ProbeShift {
  double x,y;
};

void stage2AuditGroups(
    const ceres::Map& map, const std::string& detail,
    const std::unordered_map<const double*,Stage2ProbeShift>& shifts) {
  constexpr std::array<double,6> amplitude{0.,-.00001,.00001,-.01,.01,.05};
  constexpr double eps=amplitude[2];
  struct Totals { std::array<double,amplitude.size()> cost{}; std::size_t n=0, invalid=0; double slope=0.; };
  std::map<std::string,Totals> groups;
  auto groupOf=[](const std::string& type) -> const char* {
    if (type=="ImuError") return "imu";
    if (type=="ReprojectionError" || type=="HomogeneousPointError") return "visual";
    if (type=="MarginalizationError") return "marginal";
    if (type=="RelativeHorizontalError") return "acoustic_xy";
    if (type=="DepthError") return "depth";
    if (type=="PoseError" || type=="RelativePoseError" || type=="SpeedAndBiasError" ||
        type=="BenchFixturePoseError" || type=="BenchFixtureVelocityError") return "pose_speed_prior";
    return nullptr;
  };
  for (const auto& item : map.residualBlockId2ResidualBlockSpecMap()) {
    const auto& spec=item.second;
    if (!spec.errorInterfacePtr) continue;
    const auto params=map.parameters(item.first);
    std::vector<const double*> addresses;
    bool touched=false;
    for (const auto& block : params) {
      addresses.push_back(block.second->parameters());
      touched=touched || shifts.count(addresses.back());
    }
    if (!touched) continue;
    const std::string type=spec.errorInterfacePtr->typeInfo();
    const auto* label=groupOf(type);
    auto& group=groups[label ? std::string(label) : "other_"+type];
    ++group.n;
    std::vector<std::array<double,9>> copies(params.size());
    std::vector<double> residual(spec.errorInterfacePtr->residualDim());
    std::array<double,amplitude.size()> costs{};
    const auto rows=residual.size();
    std::vector<std::vector<double>> jacobian(params.size()), ambientJacobian(params.size());
    std::vector<double*> jac(params.size(),nullptr), ambientJac(params.size(),nullptr);
    for (std::size_t i=0;i<params.size();++i) if (shifts.count(addresses[i])) {
      jacobian[i].resize(rows*params[i].second->minimalDimension());
      ambientJacobian[i].resize(rows*params[i].second->dimension());
      jac[i]=jacobian[i].data();
      ambientJac[i]=ambientJacobian[i].data();
    }
    double slope=0.;
    bool valid=true;
    for (std::size_t k=0;k<amplitude.size();++k) {
      auto trial=addresses;
      for (std::size_t i=0;i<trial.size();++i) {
        const auto shift=shifts.find(addresses[i]);
        if (shift==shifts.end() || k==0) continue;
        const auto size=params[i].second->dimension();
        if (size>copies[i].size() || size<2) { valid=false; break; }
        std::copy_n(addresses[i],size,copies[i].data());
        copies[i][0]+=amplitude[k]*shift->second.x;
        copies[i][1]+=amplitude[k]*shift->second.y;
        trial[i]=copies[i].data();
      }
      if (!valid || !spec.errorInterfacePtr->EvaluateWithMinimalJacobians(
                          trial.data(),residual.data(),k==0 ? ambientJac.data() : nullptr,k==0 ? jac.data() : nullptr)) { valid=false; break; }
      double s=0.;
      for (double value : residual) s+=value*value;
      double rho[3]={s,1.,0.};
      if (spec.lossFunctionPtr) spec.lossFunctionPtr->Evaluate(s,rho);
      costs[k]=0.5*rho[0];  // the same robust scalar objective convention as Ceres
      if (k==0) {
        // d(0.5 rho(r^T r)) / dm = rho'(r^T r) r^T J_minimal v.
        for (std::size_t i=0;i<params.size();++i) if (jac[i]) {
          const auto& shift=shifts.at(addresses[i]);
          const auto cols=params[i].second->minimalDimension();
          for (std::size_t row=0;row<rows;++row) {
            slope+=rho[1]*residual[row]*(jac[i][row*cols]*shift.x+jac[i][row*cols+1]*shift.y);
          }
        }
        if (!std::isfinite(slope)) { valid=false; break; }
      }
      if (!std::isfinite(costs[k])) { valid=false; break; }
    }
    if (!valid) { ++group.invalid; continue; }
    group.slope+=slope;
    for (std::size_t k=0;k<amplitude.size();++k) group.cost[k]+=costs[k];
  }
  Totals all;
  auto print=[&](const std::string& label,const Totals& t) {
    const auto& c=t.cost;
    LOG(INFO) << "[STAGE2_RELATIVE_XY_GROUP]" << detail << std::setprecision(17)
              << " group=" << label << " n=" << t.n << " invalid=" << t.invalid
              << " base=" << c[0] << " minus_1cm_delta=" << c[3]-c[0]
              << " plus_1cm_delta=" << c[4]-c[0] << " plus_5cm_delta=" << c[5]-c[0]
              << " fd_epsilon_m=" << eps
              << " minimal_jac_gradient_per_m=" << t.slope
              << " gradient_per_m=" << (c[2]-c[1])/(2*eps)
              << " curvature_per_m2=" << ((c[2]-c[0])+(c[1]-c[0]))/(eps*eps);
  };
  for (const auto& item : groups) {
    print(item.first,item.second);
    all.n+=item.second.n;
    all.invalid+=item.second.invalid;
    all.slope+=item.second.slope;
    for (std::size_t k=0;k<amplitude.size();++k) all.cost[k]+=item.second.cost[k];
  }
  print("total_touched",all);
}

'''
    capture = '''frameNs]() {
    if (audit) stage2AuditCeres'''
    added = r'''frameNs, active, r, s, u]() {
    if (audit) stage2AuditCeres'''
    inject = '''    LOG(INFO) << (enabled ? "[STAGE2_RELATIVE_XY_POST]"'''
    group = r'''
    const char* groupEnv=std::getenv("STAGE2_RELATIVE_XY_ATTRIBUTION_GROUPS");
    if (audit && groupEnv && std::string_view(groupEnv)=="1") {
      // Work in native world XY. Invert the factor's own leveled FRD mapping
      // for the ratio of measured-minus-predicted components.
      Eigen::Map<const Eigen::Vector4d> a(blocks[0]->parameters()+3), b(blocks[1]->parameters()+3);
      const Eigen::Vector4d qa=a.normalized(), qb=b.normalized();
      const Eigen::Vector4d q=((1.-u)*qa+(qa.dot(qb)<0. ? -1. : 1.)*u*qb).normalized();
      const Eigen::Vector2d forward(1.-2.*(q[1]*q[1]+q[2]*q[2]),2.*(q[0]*q[1]+q[3]*q[2]));
      const Eigen::Vector2d delta=-after[0]*forward-after[1]*Eigen::Vector2d(forward.y(),-forward.x());
      if (delta.allFinite() && delta.norm()>1.e-10) {
        const Eigen::Vector2d direction=delta.normalized();
        const auto begin=r.back().first, end=s.front().first;
        const auto seconds=double(end-begin)*1.e-9;
        const auto& problem=Stage2ReadOnlyMapProbe::problem(*mapPtr_);
        std::ostringstream gauge;
        std::size_t poseCount=0, speedCount=0, fixedPose=0, fixedSpeed=0;
        std::unordered_map<const double*,Stage2ProbeShift> shifts;
        auto add=[&](const std::shared_ptr<ceres::ParameterBlock>& block,double coeff,
                     std::size_t& changed,std::size_t& fixed) {
          if (std::abs(coeff)<1.e-14) return;
          const double* const x=block->parameters();
          if (!problem.HasParameterBlock(x)) return;
          if (problem.IsParameterBlockConstant(x)) { ++fixed; return; }
          shifts.emplace(x,Stage2ProbeShift{coeff*direction.x(),coeff*direction.y()});
          ++changed;
        };
        // Fixed poses, including outside the IMU window, establish the actual
        // graph anchor snapshot. None are moved by the trial.
        for (const auto& entry : statesMap_) {
          std::shared_ptr<ceres::ParameterBlock> pose;
          if (getGlobalStateParameterBlockPtr(entry.first, GlobalStates::T_WS,pose) &&
              problem.HasParameterBlock(pose->parameters()) &&
              problem.IsParameterBlockConstant(pose->parameters())) {
            if (gauge.tellp()!=std::streampos(0)) gauge << ',';
            gauge << entry.second.timestamp.toNSec();
          }
        }
        for (const auto& state : active) {
          if (state.first<=begin) continue;
          const double t=state.first>=end ? 1. : double(state.first-begin)/double(end-begin);
          // Smoothstep has zero velocity perturbation at both bracket boundaries.
          const double position=t*t*(3.-2.*t), velocity=6.*t*(1.-t)/seconds;
          std::shared_ptr<ceres::ParameterBlock> pose, speed;
          if (getGlobalStateParameterBlockPtr(state.second,GlobalStates::T_WS,pose))
            add(pose,position,poseCount,fixedPose);
          if (getSensorStateParameterBlockPtr(state.second,0,SensorStates::Imu,ImuSensorStates::SpeedAndBias,speed))
            add(speed,velocity,speedCount,fixedSpeed);
        }
        auto report=[&](const char* path,std::uint64_t beginNs,std::uint64_t endNs) {
          std::ostringstream meta;
          meta << std::setprecision(17) << " phase=post" << details << " path=" << path
               << " direction_x=" << direction.x() << " direction_y=" << direction.y()
               << " ramp_start_ns=" << beginNs << " ramp_end_ns=" << endNs
               << " active_oldest_ns=" << active.front().first << " active_newest_ns=" << active.back().first
               << " shifted_pose=" << poseCount << " shifted_speed=" << speedCount
               << " fixed_pose_in_ramp=" << fixedPose << " fixed_speed_in_ramp=" << fixedSpeed
               << " gauge_fixed_pose_ns=" << (gauge.str().empty() ? "none" : gauge.str());
          stage2AuditGroups(*mapPtr_,meta.str(),shifts);
        };
        report("smoothstep",begin,end);

        // A Galilean perturbation preserves the IMU propagation for any pair
        // whose pose and speed blocks both move. States outside the active IMU
        // window, fixed blocks, and any non-kinematic priors remain unchanged.
        shifts.clear();
        poseCount=speedCount=fixedPose=fixedSpeed=0;
        const double dtNs=double(m.movingNs-m.referenceNs);
        for (const auto& state : active) {
          const double tNs=state.first>=m.referenceNs
              ? double(state.first-m.referenceNs) : -double(m.referenceNs-state.first);
          std::shared_ptr<ceres::ParameterBlock> pose, speed;
          if (getGlobalStateParameterBlockPtr(state.second,GlobalStates::T_WS,pose))
            add(pose,tNs/dtNs,poseCount,fixedPose);
          if (getSensorStateParameterBlockPtr(state.second,0,SensorStates::Imu,ImuSensorStates::SpeedAndBias,speed))
            add(speed,1.e9/dtNs,speedCount,fixedSpeed);
        }
        report("constant_velocity",m.referenceNs,m.movingNs);
      }
    }
'''
    for old,new in ((start,fn+start),(capture,added),(inject,group+inject)):
        if original.count(old)!=1:
            raise ValueError(f'frozen group attribution anchor changed: {old[:80]!r}')
        original=original.replace(old,new)
    return original


def build(out, evidence, groups=False):
    started = time.monotonic()
    original = OVERLAY / 'build'
    original_source = OVERLAY / 'src/okvis_ros' / CERES / 'src'
    basenode = OVERLAY / 'install/lib/okvis_ros/okvis_node'
    if digest(basenode) != BASELINE_HASH or digest(original / 'okvis_node') != BASELINE_HASH:
        raise ValueError('not the frozen installed estimator and its matching build')
    flags_path = original / CERES / 'CMakeFiles/okvis_ceres.dir/flags.make'
    flags = dict(line.split(' = ', 1) for line in flags_path.read_text().splitlines()
                 if line.startswith(('CXX_DEFINES = ', 'CXX_INCLUDES = ', 'CXX_FLAGS = ')))
    if set(flags) != {'CXX_DEFINES', 'CXX_INCLUDES', 'CXX_FLAGS'}:
        raise ValueError('unsupported native build compiler flags')
    link_template_path = original / 'CMakeFiles/okvis_node.dir/link.txt'
    link_template = shlex.split(link_template_path.read_text())
    if str(LIBRARY) not in link_template or '-o' not in link_template:
        raise ValueError('expected statically linked original estimator translation unit')
    baseline_archive = original / LIBRARY
    baseline_archive_hash = digest(baseline_archive)
    baseline_cpp = original_source / 'Estimator.cpp'
    baseline_cpp_hash = digest(baseline_cpp)
    before = baseline_cpp.read_text()
    after = candidate_source(before)
    if groups:
        after = candidate_groups(after)
    out.mkdir(parents=True)
    evidence.mkdir(parents=True)
    source = out / 'src'
    source.mkdir()
    (source / 'Estimator.cpp').write_text(after)
    shutil.copy2(original_source / 'stage2_joint_sonar_range.hpp', source)
    (evidence / 'candidate.patch').write_text(''.join(difflib.unified_diff(
        before.splitlines(keepends=True), after.splitlines(keepends=True),
        'a/Estimator.cpp', 'b/Estimator.cpp')))
    obj = out / 'Estimator.cpp.o'
    archive = out / 'libokvis_ceres.a'
    executable = out / 'okvis_node'
    commands = [
        [link_template[0], *(p for group in flags.values() for p in shlex.split(group)),
         '-c', str(source / 'Estimator.cpp'), '-o', str(obj)],
        ['ar', 'r', str(archive), str(obj)],
        ['ranlib', str(archive)],
    ]
    link = [str(archive) if x == str(LIBRARY) else x for x in link_template]
    link[link.index('-o')+1] = str(executable)
    commands.append(link)
    shutil.copy2(baseline_archive, archive)
    manifest = dict(
        baseline_binary_sha256=BASELINE_HASH, baseline_estimator_cpp_sha256=baseline_cpp_hash,
        baseline_archive_sha256=baseline_archive_hash,
        experimental_estimator_cpp_sha256=digest(source / 'Estimator.cpp'),
        build_from=str(original), commands=commands, mode_env=MODE_ENV, supported_mode='1',
        scope='diagnostic only, enabled streamed RelativeHorizontalError',
        group_audit=groups,
    )
    for folder in (out, evidence):
        (folder / 'build.json').write_text(json.dumps(manifest, indent=2)+'\n')
    with (evidence / 'build.log').open('x') as log:
        for command in commands:
            subprocess.run(command, cwd=original, stdout=log, stderr=subprocess.STDOUT, check=True)
    if (digest(basenode) != BASELINE_HASH or digest(baseline_archive) != baseline_archive_hash or
            digest(baseline_cpp) != baseline_cpp_hash):
        raise RuntimeError('frozen estimator baseline changed during isolated build')
    archive_members = lambda lib: subprocess.check_output(['ar','t',str(lib)], text=True).splitlines()
    members = archive_members(archive)
    if members != archive_members(baseline_archive) or members.count(obj.name) != 1:
        raise RuntimeError('isolated archive does not have the original unique estimator member')
    strings = subprocess.check_output(['strings', str(executable)])
    if (not all(b in strings for b in (MODE_ENV.encode(), b'STAGE2_RELATIVE_XY_CERES', b'jac_xy_norm',
                                       b'oldest_imu_ns=')) or
            b'STAGE2_COVARIANCE_JACOBIAN_THREADS' in strings):
        raise RuntimeError('candidate did not link the intended probe only')
    if groups and b'STAGE2_RELATIVE_XY_GROUP' not in strings:
        raise RuntimeError('candidate did not link the group attribution probe')
    candidate_hash = digest(executable)
    for folder in (out, evidence):
        (folder / 'candidate.sha256').write_text(candidate_hash+'\n')
    (evidence / 'summary.json').write_text(json.dumps(dict(
        passed=True, candidate=str(executable), candidate_sha256=candidate_hash,
        baseline_preserved_sha256=BASELINE_HASH, baseline_source_and_archive_preserved=True,
        only_replaced_archive_member=obj.name, elapsed_s=time.monotonic()-started,
        mode_env=MODE_ENV, actual_ceres_graph=True, group_audit=groups,
        group_env='STAGE2_RELATIVE_XY_ATTRIBUTION_GROUPS' if groups else None,
        added_log_fields=['phase', 'oldest_imu_ns', 'active_imu_count', 'has', 'constant', 'fixed',
                          'tangent_dim', 'jac_xy_norm', 'native_xy_norm', 'evaluate_ok'],
    ), indent=2)+'\n')
    print(executable, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('evidence', type=Path)
    parser.add_argument('--groups', action='store_true', help='add directional cost attribution')
    args = parser.parse_args()
    out, evidence = args.out.resolve(), args.evidence.resolve()
    if out == evidence or out.exists() or evidence.exists():
        parser.error('use fresh, distinct build and evidence directories')
    if any(p.is_relative_to(OVERLAY) for p in (out, evidence)):
        parser.error('the active native build is read-only for this experiment')
    build(out, evidence, groups=args.groups)


if __name__ == '__main__':
    main()

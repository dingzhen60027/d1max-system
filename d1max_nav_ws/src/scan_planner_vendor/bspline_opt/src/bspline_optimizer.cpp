#include "bspline_opt/bspline_optimizer.h"
#include "bspline_opt/gradient_descent_optimizer.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <bspline_opt/reference_path.hpp>
#include <bspline_opt/whole_spline_collision.hpp>
#include <bspline_opt/planar_curvature_cost.hpp>
// using namespace std;

namespace scan_planner
{

  void BsplineOptimizer::setParam(rclcpp::Node *node)
  {
    const auto get_double = [node](const std::string &name, double default_value) {
      if (!node->has_parameter(name)) node->declare_parameter<double>(name, default_value);
      return node->get_parameter(name).as_double();
    };
    lambda1_ = get_double("optimization.lambda_smooth", -1.0);
    lambda2_ = get_double("optimization.lambda_collision", -1.0);
    lambda3_ = get_double("optimization.lambda_feasibility", -1.0);
    lambda4_ = get_double("optimization.lambda_fitness", -1.0);
    lambda_reference_ = get_double("optimization.lambda_reference", 0.0);
    if (!std::isfinite(lambda_reference_) || lambda_reference_ < 0.0)
      throw std::invalid_argument("lambda_reference must be finite and nonnegative");
    lambda_planar_curvature_ = get_double("optimization.lambda_planar_curvature", 0.0);
    preferred_turn_radius_ = get_double("optimization.preferred_turn_radius", 1.0);
    if (!std::isfinite(lambda_planar_curvature_) || lambda_planar_curvature_ < 0.0 ||
        !std::isfinite(preferred_turn_radius_) || preferred_turn_radius_ <= 0.0)
      throw std::invalid_argument("planar curvature weight/radius must be finite and nonnegative/positive");
    dist0_ = get_double("optimization.dist0", -1.0);
    soft_clearance_.distance=get_double("optimization.soft_clearance_distance",0.);
    const double soft_budget=get_double("optimization.soft_clearance_budget_ms",30.);
    if(!std::isfinite(soft_clearance_.distance)||soft_clearance_.distance<0.||soft_clearance_.distance>.5||
        !std::isfinite(soft_budget)||soft_budget<1.||soft_budget>100.)
      throw std::invalid_argument("invalid optional soft clearance distance/budget");
    soft_clearance_.work_budget_ms=static_cast<int>(soft_budget);
    max_vel_ = get_double("optimization.max_vel", -1.0);
    max_acc_ = get_double("optimization.max_acc", -1.0);
    if (!node->has_parameter("optimization.order")) node->declare_parameter<int>("optimization.order", 3);
    order_ = static_cast<int>(node->get_parameter("optimization.order").as_int());
  }

  void BsplineOptimizer::setEnvironment(const GridMap::Ptr &env)
  {
    this->grid_map_ = env;
  }

  bool BsplineOptimizer::coupledCurveWithinSupport(UniformBspline& curve,
      const SupportHeightCoupling& coupling,const SolveBudget::Ptr& budget) const {
    if(!coupling.active())return true;
    // This bounds only the new height parameterization, not movement or raw
    // occupancy. A finite flight plane must never become an infinite lift
    // surface. Query actual curve poses at native collision sampling density;
    // unsupported output rejects this candidate, not the incumbent/task.
    const auto result=checkWholeSplineCollision(curve,grid_map_->getResolution(),
        [&](const Eigen::Vector3d& position,double) {
          if(!solveAllowed(budget))return -1;
          return coupling.contains(position,support_height_sampler_)?0:1;
        },50000,heading_contract_);
    return result.state==SplineCollisionState::Clear;
  }

  SoftClearanceReport BsplineOptimizer::improveTrajectoryClearance(UniformBspline& accepted,
      const SoftClearanceAdmission& admission,const SoftClearanceWorkContext& context)
  {
    if(!grid_map_)return {};
    // Lateral comfort probes intentionally test points outside the accepted
    // curve. Their unknown-space diagnostics must not leak into the caller's
    // final-collision failure classification, including early quality exits.
    struct ClearProbeDiagnostics {
      GridMap& map;
      ~ClearProbeDiagnostics(){map.resetCollisionDiagnostics();}
    } clear_probe_diagnostics{*grid_map_};
    auto options=soft_clearance_;options.preferred_turn_radius=preferred_turn_radius_;
    SupportHeightCoupling support_height;
    if(support_height_sampler_) {
      support_height.prepare(accepted.getControlPoint(),accepted.getInterval(),support_height_sampler_,
          [this]{return solveAllowed(solve_budget_);});
      if(!support_height.bound()) {
        // Mixed planes have no single affine height increment. Retain the
        // already accepted curve, not a shifted XY curve with stale heights.
        SoftClearanceReport report;report.reason="mixed_support_baseline_preserved";return report;
      }
    }
    const SoftClearanceAdmission constrained_admission=[&](UniformBspline& curve,const SolveBudget::Ptr& budget) {
      return coupledCurveWithinSupport(curve,support_height,budget)&&admission(curve,budget);
    };
    return improveSoftClearance(accepted,grid_map_->getResolution(),options,
        heading_contract_,solve_budget_,[this,&support_height](const Eigen::Vector3d& position,double yaw) {
          if(!support_height.contains(position,support_height_sampler_))return -1;
          return grid_map_->getPlanningInflateOccupancy(position,yaw);
        },constrained_admission,context,support_height.active()?&support_height:nullptr);
  }

  double BsplineOptimizer::estimateSegmentYaw(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(diff(1), diff(0));
  }

  double BsplineOptimizer::estimateControlPointYaw(const Eigen::MatrixXd &q, int id) const
  {
    if (q.cols() <= 1)
      return 0.0;

    int prev_id = std::max(0, id - 1);
    int next_id = std::min(static_cast<int>(q.cols()) - 1, id + 1);
    return estimateSegmentYaw(q.col(prev_id), q.col(next_id));
  }

  void BsplineOptimizer::setControlPoints(const Eigen::MatrixXd &points)
  {
    cps_.points = points;
  }

  void BsplineOptimizer::setBsplineInterval(const double &ts) { bspline_interval_ = ts; }

  void BsplineOptimizer::recordQueryFailure(int state)
  {
    last_failure_phase_=state==2 ? "waiting_observed_space" :
        (state==1 ? "failed_final_collision":"failed_rebound_search");
  }

  void BsplineOptimizer::recordSearchFailure(ASTAR_RET result)
  {
    if (a_star_->lastSearchTimedOut()) {
      last_failure_phase_="solve_search_deadline_exceeded";
      return;
    }
    if (result==ASTAR_RET::INIT_UNOBSERVED) recordQueryFailure(2);
    else if (result==ASTAR_RET::INIT_START_OCCUPIED ||
             result==ASTAR_RET::INIT_TARGET_OCCUPIED ||
             result==ASTAR_RET::INIT_LATTICE_OCCUPIED) recordQueryFailure(1);
    else last_failure_phase_="failed_rebound_search";
  }

  namespace {
  // Walk from the middle of the ordered A* path toward this control point's
  // normal plane. Each call owns its result; neighbouring planes may not cross.
  std::optional<Eigen::Vector3d> pathPlaneIntersection(
      const std::vector<Eigen::Vector3d>& path, const Eigen::Vector3d& origin,
      const Eigen::Vector3d& normal)
  {
    int current = static_cast<int>(path.size()) / 2;
    double distance = normal.dot(path[current] - origin);
    const int step = distance >= 0.0 ? -1 : 1;
    for (int next = current + step; next >= 0 && next < static_cast<int>(path.size()); next += step) {
      const double next_distance = normal.dot(path[next] - origin);
      const double denominator = distance - next_distance;
      if (distance * next_distance <= 0.0 && std::abs(denominator) >= 1e-8) {
        Eigen::Vector3d intersection = path[current] +
            (distance / denominator) * (path[next] - path[current]);
        if (intersection.allFinite()) return intersection;
      }
      current = next;
      distance = next_distance;
    }
    return std::nullopt;
  }
  } // namespace

  bool BsplineOptimizer::assignReboundDirections(
      const std::vector<Eigen::Vector3d>& path, std::pair<int, int> collision,
      std::pair<int, int> coverage)
  {
    if (path.size() < 2) return false;
    const auto [first, last] = collision;
    std::fill(cps_.flag_temp.begin() + coverage.first,
              cps_.flag_temp.begin() + coverage.second + 1, false);
    int last_seed = -1;
    const auto seed = [&](int index, const Eigen::Vector3d& base, const Eigen::Vector3d& direction) {
      cps_.base_point[index].push_back(base);
      cps_.direction[index].push_back(direction);
      cps_.flag_temp[index] = true;
      last_seed = index;
    };

    const double resolution = grid_map_->getResolution();
    for (int j = first + 1; j < last; ++j) {
      const Eigen::Vector3d control = cps_.points.col(j);
      const auto intersection = pathPlaneIntersection(path, control,
          cps_.points.col(j + 1) - cps_.points.col(j - 1));
      if (!intersection) continue;
      const Eigen::Vector3d delta = *intersection - control;
      const double length = delta.norm();
      if (!std::isfinite(length) || length <= 1e-5) continue;
      const Eigen::Vector3d direction = delta / length;
      const double yaw = estimateControlPointYaw(cps_.points, j);
      for (double a = length; a >= 0.0; a -= resolution) {
        const bool occupied = queryOccupancy(control + a * direction, yaw) != 0;
        if (occupied || a < resolution) {
          seed(j, control + (occupied ? a + resolution : a) * direction, direction);
          break;
        }
      }
    }

    // A one-edge collision has no interior control. Seed from its midpoint.
    if (last == first + 1) {
      const Eigen::Vector3d midpoint = (cps_.points.col(first) + cps_.points.col(last)) * 0.5;
      const auto intersection = pathPlaneIntersection(path, midpoint,
          cps_.points.col(last) - cps_.points.col(first));
      if (intersection && (*intersection - midpoint).norm() > 0.01)
        seed(first, cps_.points.col(first), (*intersection - midpoint).normalized());
    }
    if (last_seed < 0) return false;

    // Only propagate a constraint pair appended in this segment. Retain the
    // original right-to-left preference between independently seeded controls.
    int source = last_seed;
    for (int j = coverage.second; j >= coverage.first; --j) {
      if (cps_.flag_temp[j]) {
        source = j;
      } else {
        cps_.base_point[j].push_back(cps_.base_point[source].back());
        cps_.direction[j].push_back(cps_.direction[source].back());
      }
    }
    return true;
  }

  std::vector<std::vector<Eigen::Vector3d>> BsplineOptimizer::initControlPoints(Eigen::MatrixXd &init_points, bool flag_first_init /*= true*/)
  {
    if (flag_first_init) use_actual_stair_curve_=false;
    return initControlPointsImpl(init_points,flag_first_init);
  }

  std::vector<std::vector<Eigen::Vector3d>> BsplineOptimizer::initControlPointsWithSpline(
      Eigen::MatrixXd &init_points, double interval, bool flag_first_init)
  {
    if (!std::isfinite(interval) || interval<=0.) {
      control_points_initialized_=false;
      use_actual_stair_curve_=false;
      last_failure_phase_="failed_curve_validation";
      return {};
    }
    bspline_interval_=interval;
    use_actual_stair_curve_=true;
    return initControlPointsImpl(init_points,flag_first_init);
  }

  bool BsplineOptimizer::actualStairCurveClear(const Eigen::MatrixXd &points)
  {
    if (!use_actual_stair_curve_ || !grid_map_ ||
        !grid_map_->hasQuerySupportHeightProvider() || !solveAllowed(solve_budget_) ||
        order_!=3 || points.rows()!=3 || points.cols()<=2*order_ ||
        !points.allFinite() || !std::isfinite(bspline_interval_) || bspline_interval_<=0.)
      return false;
    UniformBspline curve(points,3,bspline_interval_);
    const auto collision=checkWholeSplineCollision(curve,grid_map_->getResolution(),
        [this](const Eigen::Vector3d &position,double yaw) {
          return queryOccupancy(position,yaw);
        },50000,heading_contract_);
    return collision.state==SplineCollisionState::Clear && solveAllowed(solve_budget_);
  }

  std::vector<std::vector<Eigen::Vector3d>> BsplineOptimizer::initControlPointsImpl(
      Eigen::MatrixXd &init_points, bool flag_first_init)
  {
    control_points_initialized_=false;
    if (flag_first_init) last_failure_phase_.clear();
    if (!solveAllowed(solve_budget_)) return {};
    if (init_points.rows()!=3 || init_points.cols()<=2*order_ || !init_points.allFinite()) return {};
    if (flag_first_init)
    {
      cps_.clearance = dist0_;
      cps_.resize(init_points.cols());
      cps_.points = init_points;
    }

    /*** Segment the initial trajectory according to obstacles ***/
    constexpr int ENOUGH_INTERVAL = 2;
    double maximum_segment=0.;
    for (int i=1; i<init_points.cols(); ++i)
      maximum_segment=std::max(maximum_segment, (init_points.col(i)-init_points.col(i-1)).norm());
    const double step_size=std::min(1., grid_map_->getResolution()*.5/std::max(maximum_segment, 1e-6));
    int in_id = -1, out_id = -1;
    vector<std::pair<int, int>> segment_ids;
    int same_occ_state_times = ENOUGH_INTERVAL + 1;
    bool occ, last_occ = false;
    int last_query_state=0;
    bool actual_curve_checked=false;
    bool flag_got_start = false, flag_got_end = false, flag_got_end_maybe = false;
    int i_end = (int)init_points.cols() - order_; // Include the terminal third.
    for (int i = order_; i <= i_end; ++i)
    {
      for (double a = 1.0; a >= 0.0; a -= step_size)
      {
        if (!solveAllowed(solve_budget_)) return {};
        Eigen::Vector3d sample_pt = a * init_points.col(i - 1) + (1 - a) * init_points.col(i);
        double sample_yaw = estimateSegmentYaw(init_points.col(i - 1), init_points.col(i));
        last_query_state = queryOccupancy(sample_pt, sample_yaw);
        occ = last_query_state!=0;
        // Control points are not body positions. Only when the polygon proxy
        // reports a collision, query the actual cubic once using the same
        // native footprint/heading contract as final admission. This avoids
        // adding full-curve work to collision-free polygon iterations.
        if (occ && !actual_curve_checked) {
          actual_curve_checked=true;
          if (actualStairCurveClear(init_points)) {
            control_points_initialized_=true;
            return {};
          }
          if (!solveAllowed(solve_budget_)) return {};
        }
        // cout << setprecision(5);
        // cout << (a * init_points.col(i-1) + (1-a) * init_points.col(i)).transpose() << " occ1=" << occ << endl;

        if (occ && !last_occ)
        {
          if (same_occ_state_times > ENOUGH_INTERVAL || i == order_)
          {
            in_id = i - 1;
            flag_got_start = true;
          }
          same_occ_state_times = 0;
          flag_got_end_maybe = false; // terminate in advance
        }
        else if (!occ && last_occ)
        {
          out_id = i;
          flag_got_end_maybe = true;
          same_occ_state_times = 0;
        }
        else
        {
          ++same_occ_state_times;
        }

        if (flag_got_end_maybe && (same_occ_state_times > ENOUGH_INTERVAL || (i == (int)init_points.cols() - order_)))
        {
          flag_got_end_maybe = false;
          flag_got_end = true;
        }

        last_occ = occ;

        if (flag_got_start && flag_got_end)
        {
          flag_got_start = false;
          flag_got_end = false;
          if (in_id >= 0 && out_id >= in_id && out_id < init_points.cols())
            segment_ids.push_back(std::pair<int, int>(in_id, out_id));
          else
            RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                        "Skip invalid collision segment: in_id=%d, out_id=%d", in_id, out_id);
        }
      }
    }

    // A collision that reaches the fixed terminal controls has no free exit.
    if (flag_got_start && !flag_got_end) {
      recordQueryFailure(last_query_state);
      return {};
    }

    /*** a star search ***/
    vector<vector<Eigen::Vector3d>> a_star_paths;
    for (size_t i = 0; i < segment_ids.size(); ++i)
    {
      //cout << "in=" << in.transpose() << " out=" << out.transpose() << endl;
      Eigen::Vector3d in(init_points.col(segment_ids[i].first)), out(init_points.col(segment_ids[i].second));
      ASTAR_RET ret = a_star_->AstarSearch(grid_map_->getResolution(), in, out);
      if (ret == ASTAR_RET::SUCCESS)
      {
        vector<Eigen::Vector3d> path = a_star_->getPath();
        if (path.size() < 2)
        {
          RCLCPP_WARN(rclcpp::get_logger("bspline_opt"), "A-star path has fewer than 2 points");
          return a_star_paths;
        }
        a_star_paths.push_back(path);
      }
      else
      {
        recordSearchFailure(ret);
        const double yaw=estimateSegmentYaw(in,out);
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
            "A-star failed; aborting optimization: ret=%d segment=%zu controls=%d..%d "
            "in=(%.6f %.6f %.6f) out=(%.6f %.6f %.6f) yaw=%.6f query=(%d,%d) adjust_endpoints=true",
            static_cast<int>(ret),i,segment_ids[i].first,segment_ids[i].second,
            in.x(),in.y(),in.z(),out.x(),out.y(),out.z(),yaw,
            queryOccupancy(in,yaw),queryOccupancy(out,yaw));
        return a_star_paths;
      }
    }

    /*** calculate bounds ***/
    int id_low_bound, id_up_bound;
    vector<std::pair<int, int>> bounds(segment_ids.size());
    for (size_t i = 0; i < segment_ids.size(); i++)
    {

      if (i == 0) // first segment
      {
        id_low_bound = order_;
        if (segment_ids.size() > 1)
        {
          id_up_bound = (int)(((segment_ids[0].second + segment_ids[1].first) - 1.0f) / 2); // id_up_bound : -1.0f fix()
        }
        else
        {
          id_up_bound = init_points.cols() - order_ - 1;
        }
      }
      else if (i == segment_ids.size() - 1) // last segment, i != 0 here
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = init_points.cols() - order_ - 1;
      }
      else
      {
        id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) / 2); // id_low_bound : +1.0f ceil()
        id_up_bound = (int)(((segment_ids[i].second + segment_ids[i + 1].first) - 1.0f) / 2);  // id_up_bound : -1.0f fix()
      }

      bounds[i] = std::pair<int, int>(id_low_bound, id_up_bound);
    }

    // cout << "+++++++++" << endl;
    // for ( int j=0; j<bounds.size(); ++j )
    // {
    //   cout << bounds[j].first << "  " << bounds[j].second << endl;
    // }

    /*** Adjust segment length ***/
    vector<std::pair<int, int>> final_segment_ids(segment_ids.size());
    constexpr double MINIMUM_PERCENT = 0.0; // Each segment is guaranteed to have sufficient points to generate sufficient thrust
    int minimum_points = round(init_points.cols() * MINIMUM_PERCENT), num_points;
    for (size_t i = 0; i < segment_ids.size(); i++)
    {
      /*** Adjust segment length ***/
      num_points = segment_ids[i].second - segment_ids[i].first + 1;
      //cout << "i = " << i << " first = " << segment_ids[i].first << " second = " << segment_ids[i].second << endl;
      if (num_points < minimum_points)
      {
        double add_points_each_side = (int)(((minimum_points - num_points) + 1.0f) / 2);

        final_segment_ids[i].first = segment_ids[i].first - add_points_each_side >= bounds[i].first ? segment_ids[i].first - add_points_each_side : bounds[i].first;

        final_segment_ids[i].second = segment_ids[i].second + add_points_each_side <= bounds[i].second ? segment_ids[i].second + add_points_each_side : bounds[i].second;
      }
      else
      {
        final_segment_ids[i].first = segment_ids[i].first;
        final_segment_ids[i].second = segment_ids[i].second;
      }

      //cout << "final:" << "i = " << i << " first = " << final_segment_ids[i].first << " second = " << final_segment_ids[i].second << endl;
    }

    for (size_t i = 0; i < segment_ids.size(); ++i) {
      assignReboundDirections(a_star_paths[i], segment_ids[i], final_segment_ids[i]);
    }

    control_points_initialized_=true;
    return a_star_paths;
  }

  int BsplineOptimizer::earlyExit(void *func_data, const double *x, const double *g, const double fx, const double xnorm, const double gnorm, const double step, int n, int k, int ls)
  {
    BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);
    // cout << "k=" << k << endl;
    // cout << "opt->flag_continue_to_optimize_=" << opt->flag_continue_to_optimize_ << endl;
    return (!solveAllowed(opt->solve_budget_) || opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
  }

  double BsplineOptimizer::costFunctionRebound(void *func_data, const double *x, double *grad, const int n)
  {
    BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

    double cost;
    opt->combineCostRebound(x, grad, cost, n);

    opt->iter_num_ += 1;
    return cost;
  }

  double BsplineOptimizer::costFunctionRefine(void *func_data, const double *x, double *grad, const int n)
  {
    BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

    double cost;
    opt->combineCostRefine(x, grad, cost, n);

    opt->iter_num_ += 1;
    return cost;
  }

  void BsplineOptimizer::calcDistanceCostRebound(const Eigen::MatrixXd &q, double &cost,
                                                 Eigen::MatrixXd &gradient, int iter_num, double smoothness_cost)
  {
    cost = 0.0;
    int end_idx = q.cols() - order_;
    double demarcation = cps_.clearance;
    double a = 3 * demarcation, b = -3 * pow(demarcation, 2), c = pow(demarcation, 3);

    force_stop_type_ = DONT_STOP;
    if (iter_num > 3 && smoothness_cost / (cps_.size - 2 * order_) < 0.1) // 0.1 is an experimental value that indicates the trajectory is smooth enough.
    {
      check_collision_and_rebound();
    }

    /*** calculate distance cost and gradient ***/
    for (auto i = order_; i < end_idx; ++i)
    {
      for (size_t j = 0; j < cps_.direction[i].size(); ++j)
      {
        double dist = (cps_.points.col(i) - cps_.base_point[i][j]).dot(cps_.direction[i][j]);
        double dist_err = cps_.clearance - dist;
        Eigen::Vector3d dist_grad = cps_.direction[i][j];

        if (dist_err < 0)
        {
          /* do nothing */
        }
        else if (dist_err < demarcation)
        {
          cost += pow(dist_err, 3);
          gradient.col(i) += -3.0 * dist_err * dist_err * dist_grad;
        }
        else
        {
          cost += a * dist_err * dist_err + b * dist_err + c;
          gradient.col(i) += -(2.0 * a * dist_err + b) * dist_grad;
        }
      }
    }
  }

  void BsplineOptimizer::calcFitnessCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient)
  {

    cost = 0.0;

    int end_idx = q.cols() - order_;

    // def: f = |x*v|^2/a^2 + |x×v|^2/b^2
    double a2 = 25, b2 = 1;
    for (auto i = order_ - 1; i < end_idx + 1; ++i)
    {
      Eigen::Vector3d x = (q.col(i - 1) + 4 * q.col(i) + q.col(i + 1)) / 6.0 - ref_pts_[i - 1];
      Eigen::Vector3d v = (ref_pts_[i] - ref_pts_[i - 2]).normalized();

      double xdotv = x.dot(v);
      Eigen::Vector3d xcrossv = x.cross(v);

      double f = pow((xdotv), 2) / a2 + pow(xcrossv.norm(), 2) / b2;
      cost += f;

      Eigen::Matrix3d m;
      m << 0, -v(2), v(1), v(2), 0, -v(0), -v(1), v(0), 0;
      Eigen::Vector3d df_dx = 2 * xdotv / a2 * v + 2 / b2 * m * xcrossv;

      gradient.col(i - 1) += df_dx / 6;
      gradient.col(i) += 4 * df_dx / 6;
      gradient.col(i + 1) += df_dx / 6;
    }
  }

  void BsplineOptimizer::calcSmoothnessCost(const Eigen::MatrixXd &q, double &cost,
                                            Eigen::MatrixXd &gradient, bool falg_use_jerk /* = true*/)
  {

    cost = 0.0;

    if (falg_use_jerk)
    {
      Eigen::Vector3d jerk, temp_j;

      for (int i = 0; i < q.cols() - 3; i++)
      {
        /* evaluate jerk */
        jerk = q.col(i + 3) - 3 * q.col(i + 2) + 3 * q.col(i + 1) - q.col(i);
        cost += jerk.squaredNorm();
        temp_j = 2.0 * jerk;
        /* jerk gradient */
        gradient.col(i + 0) += -temp_j;
        gradient.col(i + 1) += 3.0 * temp_j;
        gradient.col(i + 2) += -3.0 * temp_j;
        gradient.col(i + 3) += temp_j;
      }
    }
    else
    {
      Eigen::Vector3d acc, temp_acc;

      for (int i = 0; i < q.cols() - 2; i++)
      {
        /* evaluate acc */
        acc = q.col(i + 2) - 2 * q.col(i + 1) + q.col(i);
        cost += acc.squaredNorm();
        temp_acc = 2.0 * acc;
        /* acc gradient */
        gradient.col(i + 0) += temp_acc;
        gradient.col(i + 1) += -2.0 * temp_acc;
        gradient.col(i + 2) += temp_acc;
      }
    }
  }

  void BsplineOptimizer::calcFeasibilityCost(const Eigen::MatrixXd &q, double &cost,
                                             Eigen::MatrixXd &gradient)
  {

    //#define SECOND_DERIVATIVE_CONTINOUS

#ifdef SECOND_DERIVATIVE_CONTINOUS

    cost = 0.0;
    double demarcation = 1.0; // 1m/s, 1m/s/s
    double ar = 3 * demarcation, br = -3 * pow(demarcation, 2), cr = pow(demarcation, 3);
    double al = ar, bl = -br, cl = cr;

    /* abbreviation */
    double ts, ts_inv2, ts_inv3;
    ts = bspline_interval_;
    ts_inv2 = 1 / ts / ts;
    ts_inv3 = 1 / ts / ts / ts;

    /* velocity feasibility */
    for (int i = 0; i < q.cols() - 1; i++)
    {
      Eigen::Vector3d vi = (q.col(i + 1) - q.col(i)) / ts;

      for (int j = 0; j < 3; j++)
      {
        if (vi(j) > max_vel_ + demarcation)
        {
          double diff = vi(j) - max_vel_;
          cost += (ar * diff * diff + br * diff + cr) * ts_inv3; // multiply ts_inv3 to make vel and acc has similar magnitude

          double grad = (2.0 * ar * diff + br) / ts * ts_inv3;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else if (vi(j) > max_vel_)
        {
          double diff = vi(j) - max_vel_;
          cost += pow(diff, 3) * ts_inv3;
          ;

          double grad = 3 * diff * diff / ts * ts_inv3;
          ;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else if (vi(j) < -(max_vel_ + demarcation))
        {
          double diff = vi(j) + max_vel_;
          cost += (al * diff * diff + bl * diff + cl) * ts_inv3;

          double grad = (2.0 * al * diff + bl) / ts * ts_inv3;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else if (vi(j) < -max_vel_)
        {
          double diff = vi(j) + max_vel_;
          cost += -pow(diff, 3) * ts_inv3;

          double grad = -3 * diff * diff / ts * ts_inv3;
          gradient(j, i + 0) += -grad;
          gradient(j, i + 1) += grad;
        }
        else
        {
          /* nothing happened */
        }
      }
    }

    /* acceleration feasibility */
    for (int i = 0; i < q.cols() - 2; i++)
    {
      Eigen::Vector3d ai = (q.col(i + 2) - 2 * q.col(i + 1) + q.col(i)) * ts_inv2;

      for (int j = 0; j < 3; j++)
      {
        if (ai(j) > max_acc_ + demarcation)
        {
          double diff = ai(j) - max_acc_;
          cost += ar * diff * diff + br * diff + cr;

          double grad = (2.0 * ar * diff + br) * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else if (ai(j) > max_acc_)
        {
          double diff = ai(j) - max_acc_;
          cost += pow(diff, 3);

          double grad = 3 * diff * diff * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else if (ai(j) < -(max_acc_ + demarcation))
        {
          double diff = ai(j) + max_acc_;
          cost += al * diff * diff + bl * diff + cl;

          double grad = (2.0 * al * diff + bl) * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else if (ai(j) < -max_acc_)
        {
          double diff = ai(j) + max_acc_;
          cost += -pow(diff, 3);

          double grad = -3 * diff * diff * ts_inv2;
          gradient(j, i + 0) += grad;
          gradient(j, i + 1) += -2 * grad;
          gradient(j, i + 2) += grad;
        }
        else
        {
          /* nothing happened */
        }
      }
    }

#else

    cost = 0.0;
    /* abbreviation */
    double ts, /*vm2, am2, */ ts_inv2;
    // vm2 = max_vel_ * max_vel_;
    // am2 = max_acc_ * max_acc_;

    ts = bspline_interval_;
    ts_inv2 = 1 / ts / ts;

    /* velocity feasibility */
    for (int i = 0; i < q.cols() - 1; i++)
    {
      Eigen::Vector3d vi = (q.col(i + 1) - q.col(i)) / ts;

      //cout << "temp_v * vi=" ;
      for (int j = 0; j < 3; j++)
      {
        if (vi(j) > max_vel_)
        {
          // cout << "fuck VEL" << endl;
          // cout << vi(j) << endl;
          cost += pow(vi(j) - max_vel_, 2) * ts_inv2; // multiply ts_inv3 to make vel and acc has similar magnitude

          gradient(j, i + 0) += -2 * (vi(j) - max_vel_) / ts * ts_inv2;
          gradient(j, i + 1) += 2 * (vi(j) - max_vel_) / ts * ts_inv2;
        }
        else if (vi(j) < -max_vel_)
        {
          cost += pow(vi(j) + max_vel_, 2) * ts_inv2;

          gradient(j, i + 0) += -2 * (vi(j) + max_vel_) / ts * ts_inv2;
          gradient(j, i + 1) += 2 * (vi(j) + max_vel_) / ts * ts_inv2;
        }
        else
        {
          /* code */
        }
      }
    }

    /* acceleration feasibility */
    for (int i = 0; i < q.cols() - 2; i++)
    {
      Eigen::Vector3d ai = (q.col(i + 2) - 2 * q.col(i + 1) + q.col(i)) * ts_inv2;

      //cout << "temp_a * ai=" ;
      for (int j = 0; j < 3; j++)
      {
        if (ai(j) > max_acc_)
        {
          // cout << "fuck ACC" << endl;
          // cout << ai(j) << endl;
          cost += pow(ai(j) - max_acc_, 2);

          gradient(j, i + 0) += 2 * (ai(j) - max_acc_) * ts_inv2;
          gradient(j, i + 1) += -4 * (ai(j) - max_acc_) * ts_inv2;
          gradient(j, i + 2) += 2 * (ai(j) - max_acc_) * ts_inv2;
        }
        else if (ai(j) < -max_acc_)
        {
          cost += pow(ai(j) + max_acc_, 2);

          gradient(j, i + 0) += 2 * (ai(j) + max_acc_) * ts_inv2;
          gradient(j, i + 1) += -4 * (ai(j) + max_acc_) * ts_inv2;
          gradient(j, i + 2) += 2 * (ai(j) + max_acc_) * ts_inv2;
        }
        else
        {
          /* code */
        }
      }
      //cout << endl;
    }

#endif
  }

  bool BsplineOptimizer::check_collision_and_rebound(void)
  {
    if (!solveAllowed(solve_budget_)) {
      force_stop_type_=STOP_FOR_ERROR;
      return false;
    }
    int last_query_state=0;
    bool actual_curve_checked=false;
    const auto query=[&](const Eigen::Vector3d &point,double yaw) {
      last_query_state=queryOccupancy(point,yaw);return last_query_state;
    };

    int end_idx = cps_.size - order_;

    /*** Check and segment the initial trajectory according to obstacles ***/
    int in_id, out_id;
    vector<std::pair<int, int>> segment_ids;
    bool flag_new_obs_valid = false;
    int i_end = end_idx;
    for (int i = order_ - 1; i <= i_end; ++i)
    {

      bool occ = query(cps_.points.col(i), estimateControlPointYaw(cps_.points, i));

      /*** check if the new collision will be valid ***/
      if (occ)
      {
        for (size_t k = 0; k < cps_.direction[i].size(); ++k)
        {
          cout.precision(2);
          if ((cps_.points.col(i) - cps_.base_point[i][k]).dot(cps_.direction[i][k]) < 1 * grid_map_->getResolution()) // current point is outside all the collision_points.
          {
            occ = false; // Not really takes effect, just for better hunman understanding.
            break;
          }
        }
      }

      if (occ)
      {
        if (!actual_curve_checked) {
          actual_curve_checked=true;
          if (actualStairCurveClear(cps_.points)) return false;
          if (!solveAllowed(solve_budget_)) {
            force_stop_type_=STOP_FOR_ERROR;
            return false;
          }
        }
        flag_new_obs_valid = true;

        int j;
        for (j = i - 1; j >= 0; --j)
        {
          occ = query(cps_.points.col(j), estimateControlPointYaw(cps_.points, j));
          if (!occ)
          {
            in_id = j;
            break;
          }
        }
        if (j < 0) // fail to get the obs free point
        {
          recordQueryFailure(last_query_state);
          RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"), "The robot is inside an obstacle");
          control_points_initialized_=false;
          force_stop_type_=STOP_FOR_ERROR;
          return false;
        }

        for (j = i + 1; j < cps_.size; ++j)
        {
          occ = query(cps_.points.col(j), estimateControlPointYaw(cps_.points, j));

          if (!occ)
          {
            out_id = j;
            break;
          }
        }
        if (j >= cps_.size) // fail to get the obs free point
        {
          recordQueryFailure(last_query_state);
          RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                      "Trajectory terminal point is in an obstacle; skip this plan");

          force_stop_type_ = STOP_FOR_ERROR;
          control_points_initialized_=false;
          return false;
        }

        i = j + 1;

        segment_ids.push_back(std::pair<int, int>(in_id, out_id));
      }
    }

    if (flag_new_obs_valid)
    {
      vector<vector<Eigen::Vector3d>> a_star_paths;
      for (size_t i = 0; i < segment_ids.size(); ++i)
      {
        /*** a star search ***/
        Eigen::Vector3d in(cps_.points.col(segment_ids[i].first)), out(cps_.points.col(segment_ids[i].second));
        ASTAR_RET ret = a_star_->AstarSearch(grid_map_->getResolution(), in, out);
        if (ret == ASTAR_RET::SUCCESS)
        {
          vector<Eigen::Vector3d> path = a_star_->getPath();
          if (path.size() < 2)
          {
            RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                        "A-star path has fewer than 2 points; drop collision segment");
            control_points_initialized_=false;
            force_stop_type_=STOP_FOR_ERROR;
            return false;
          }
          a_star_paths.push_back(path);
        }
        else if (ret == ASTAR_RET::SEARCH_ERR && !a_star_->lastSearchTimedOut() &&
                 i + 1 < segment_ids.size())
        {
          segment_ids[i].second = segment_ids[i + 1].second;
          segment_ids.erase(segment_ids.begin() + i + 1);
          --i;
          RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                      "A-star failed on a collision segment; merge it with the next segment");
        }
        else
        {
          recordSearchFailure(ret);
          const double yaw=estimateSegmentYaw(in,out);
          RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
              "A-star error in rebound: ret=%d segment=%zu controls=%d..%d "
              "in=(%.6f %.6f %.6f) out=(%.6f %.6f %.6f) yaw=%.6f query=(%d,%d) adjust_endpoints=true",
              static_cast<int>(ret),i,segment_ids[i].first,segment_ids[i].second,
              in.x(),in.y(),in.z(),out.x(),out.y(),out.z(),yaw,
              queryOccupancy(in,yaw),queryOccupancy(out,yaw));
          control_points_initialized_=false;
          force_stop_type_=STOP_FOR_ERROR;
          return false;
        }
      }

      bool added_direction = false;
      for (size_t i = 0; i < segment_ids.size(); ++i) {
        if (assignReboundDirections(a_star_paths[i], segment_ids[i], segment_ids[i]))
          added_direction = true;
      }
      // With no new gradient, restarting L-BFGS would repeat the same solve.
      // Let its current iteration finish; the final whole-curve check still runs.
      if (!added_direction) return false;
      force_stop_type_ = STOP_FOR_REBOUND;
      return true;
    }

    return false;
  }

  bool BsplineOptimizer::BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts)
  {
    if (!control_points_initialized_) return false;
    setBsplineInterval(ts);
    if(order_==3) support_height_coupling_.prepare(cps_.points, ts, support_height_sampler_,
        [this]{return solveAllowed(solve_budget_);});
    else support_height_coupling_.reset();

    bool flag_success = rebound_optimize();

    optimal_points = cps_.points;

    return flag_success;
  }

  bool BsplineOptimizer::BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points, const double ts, Eigen::MatrixXd &optimal_points)
  {

    setControlPoints(init_points);
    setBsplineInterval(ts);
    if(order_==3) support_height_coupling_.prepare(cps_.points, ts, support_height_sampler_,
        [this]{return solveAllowed(solve_budget_);});
    else support_height_coupling_.reset();

    if (!refine_optimize() || !solveAllowed(solve_budget_)) return false;

    // Refinement minimizes fitting error and can cut a corner of the retimed
    // detour. Both its result and the input fit use the rebound heading model,
    // support surface and full collision query. The caller still checks p/v/a
    // after the final knot interval is chosen and validates the submitted curve.
    const auto clear = [&](const Eigen::MatrixXd& controls) {
      UniformBspline curve(controls, order_, ts);
      if (!coupledCurveWithinSupport(curve, support_height_coupling_, solve_budget_)) {
        last_failure_phase_ = "failed_optimization";
        return false;
      }
      const auto collision = checkWholeSplineCollision(curve, grid_map_->getResolution(),
          [this](const Eigen::Vector3d& position, double yaw) { return queryOccupancy(position, yaw); },
          50000, heading_contract_);
      if (!solveAllowed(solve_budget_)) return false;
      if (collision.state == SplineCollisionState::Clear) return true;
      last_failure_phase_ = collision.state == SplineCollisionState::Collision
          ? (collision.occupancy == 2 ? "waiting_observed_space" : "failed_final_collision")
          : "failed_curve_validation";
      return false;
    };
    if (clear(cps_.points)) {
      optimal_points = cps_.points;
    } else {
      if (!solveAllowed(solve_budget_) || cps_.points.isApprox(init_points, 0.) || !clear(init_points))
        return false;
      optimal_points = init_points;
    }
    last_failure_phase_.clear();
    return true;
  }

  bool BsplineOptimizer::rebound_optimize()
  {
    last_failure_phase_.clear();
    if (!solveAllowed(solve_budget_)) return false;
    iter_num_ = 0;
    int start_id = order_;
    int end_id = this->cps_.size - order_;
    variable_num_ = 3 * (end_id - start_id);
    double final_cost;

    auto t0 = std::chrono::steady_clock::now();
    auto t1 = t0;
    auto t2 = t0;
    int restart_nums = 0, rebound_times = 0;
    bool corrected_rounding_retry_used = false;
    ;
    bool flag_force_return, flag_occ, success;
    new_lambda2_ = lambda2_;
    constexpr int MAX_RESART_NUMS_SET = 3;
    do
    {
      /* ---------- prepare ---------- */
      if (!solveAllowed(solve_budget_)) return false;
      min_cost_ = std::numeric_limits<double>::max();
      iter_num_ = 0;
      flag_force_return = false;
      flag_occ = false;
      success = false;

      double q[variable_num_];
      memcpy(q, cps_.points.data() + 3 * start_id, variable_num_ * sizeof(q[0]));

      lbfgs::lbfgs_parameter_t lbfgs_params;
      lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
      lbfgs_params.mem_size = 16;
      lbfgs_params.max_iterations = 200;
      lbfgs_params.g_epsilon = 0.01;
      // Preserve successful flat optimization exactly. A stair support scope binds
      // this provider for both the owner and its immutable solve snapshot.
      // Only the cubic interpolation direction changes; no failed result is
      // accepted and the original solve budget and full checks still apply.
      lbfgs_params.corrected_cubic_bound =
          corrected_rounding_retry_used ||
          (grid_map_ && grid_map_->hasQuerySupportHeightProvider());

      /* ---------- optimize ---------- */
      t1 = std::chrono::steady_clock::now();
      int result = lbfgs::lbfgs_optimize(variable_num_, q, &final_cost, BsplineOptimizer::costFunctionRebound, NULL, BsplineOptimizer::earlyExit, this, &lbfgs_params);
      if (!solveAllowed(solve_budget_)) return false;
      if (result == lbfgs::LBFGSERR_ROUNDING_ERROR &&
          !lbfgs_params.corrected_cubic_bound && !corrected_rounding_retry_used &&
          control_points_initialized_ && force_stop_type_ == DONT_STOP)
      {
        // One numerical recovery for this complete Rebound call, not another
        // per-collision/rebound restart. Keep the original absolute budget.
        corrected_rounding_retry_used = true;
        lbfgs_params.corrected_cubic_bound = true;
        // A failed line search restores q to its last accepted iterate, but
        // the callback may have left cps_ at a rejected trial. Fixed PVA
        // columns lie outside this variable block and are never rewritten.
        restoreOptimizationVariables(q, variable_num_);
        result = lbfgs::lbfgs_optimize(variable_num_, q, &final_cost,
            BsplineOptimizer::costFunctionRebound, NULL,
            BsplineOptimizer::earlyExit, this, &lbfgs_params);
        if (!solveAllowed(solve_budget_)) return false;
      }
      // An unsuccessful line search may leave cps_ at its rejected trial.
      // For the constrained parameterization, publish/check the accepted q
      // with exactly the same height mapping used by the cost function.
      if (support_height_coupling_.active()) restoreOptimizationVariables(q, variable_num_);
      t2 = std::chrono::steady_clock::now();
      double time_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
      double total_time_ms = std::chrono::duration<double, std::milli>(t2 - t0).count();

      /* ---------- success temporary, check collision again ---------- */
      if (result == lbfgs::LBFGS_CONVERGENCE ||
          result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
          result == lbfgs::LBFGS_ALREADY_MINIMIZED ||
          result == lbfgs::LBFGS_STOP)
      {
        //ROS_WARN("Solver error in planning!, return = %s", lbfgs::lbfgs_strerror(result));
        flag_force_return = false;

        UniformBspline traj = UniformBspline(cps_.points, 3, bspline_interval_);
        if(!coupledCurveWithinSupport(traj,support_height_coupling_,solve_budget_)) {
          RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
              "SupportHeightCoupling rejected rebound candidate outside bound finite plane; keep incumbent");
          last_failure_phase_="failed_optimization";return false;
        }
        const auto collision=checkWholeSplineCollision(traj,grid_map_->getResolution(),
            [this](const Eigen::Vector3d &position,double yaw) {
              return queryOccupancy(position,yaw);
            },50000,heading_contract_);
        if (collision.state==SplineCollisionState::InvalidInput ||
            collision.state==SplineCollisionState::SampleBudgetExceeded) {
          last_failure_phase_="failed_curve_validation";
          RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
              "Full spline collision check rejected: state=%d queries=%zu",
              static_cast<int>(collision.state),collision.queries);
          return false;
        }
        flag_occ=collision.state==SplineCollisionState::Collision;
        if (flag_occ) {
          last_failure_phase_=collision.occupancy==2 ?
              "waiting_observed_space":"failed_final_collision";
          RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
              "Full spline collision: t=%.6f/%.6f state=%d queries=%zu restart=%d "
              "xyz=(%.6f %.6f %.6f) yaw=%.6f v=(%.6f %.6f %.6f) preview_body_heading=%d measured_yaw=%.6f",
              collision.time,traj.getTimeSum(),collision.occupancy,collision.queries,restart_nums,
              collision.position.x(),collision.position.y(),collision.position.z(),collision.yaw,
              collision.velocity.x(),collision.velocity.y(),collision.velocity.z(),
              heading_contract_.preview_only_enabled?1:0,heading_contract_.measured_yaw);
          if (collision.time<=bspline_interval_) {
            RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                "First three control points are in obstacles; t=%f",collision.time);
            return false;
          }
        }

        if (!flag_occ)
        {
          last_failure_phase_.clear();
          printf("\033[32miter(+1)=%d,time(ms)=%5.3f,total_t(ms)=%5.3f,cost=%5.3f\n\033[0m", iter_num_, time_ms, total_time_ms, final_cost);
          success = true;
        }
        else // restart
        {
          restart_nums++;
          initControlPoints(cps_.points, false);
          if (!control_points_initialized_) return false;
          new_lambda2_ *= 2;

          printf("\033[32miter(+1)=%d,time(ms)=%5.3f,keep optimizing\n\033[0m", iter_num_, time_ms);
        }
      }
      else if (result == lbfgs::LBFGSERR_CANCELED)
      {
        flag_force_return = true;
        rebound_times++;
        cout << "iter=" << iter_num_ << ",time(ms)=" << time_ms << ",rebound." << endl;
      }
      else
      {
        last_failure_phase_ = result == lbfgs::LBFGSERR_ROUNDING_ERROR ?
            "failed_rebound_linesearch_rounding" :
            "failed_rebound_optimizer_" + std::to_string(result);
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                    "Solver error. Return=%d, %s; skip this plan", result, lbfgs::lbfgs_strerror(result));
        // while (ros::ok());
      }

    } while ((flag_occ && restart_nums < MAX_RESART_NUMS_SET) ||
             (flag_force_return && force_stop_type_ == STOP_FOR_REBOUND && rebound_times <= 20));

    return success;
  }

  bool BsplineOptimizer::refine_optimize()
  {
    last_failure_phase_.clear();
    if (!solveAllowed(solve_budget_)) return false;
    iter_num_ = 0;
    int start_id = order_;
    int end_id = this->cps_.points.cols() - order_;
    variable_num_ = 3 * (end_id - start_id);

    double q[variable_num_];
    double final_cost;

    memcpy(q, cps_.points.data() + 3 * start_id, variable_num_ * sizeof(q[0]));

    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
    lbfgs_params.mem_size = 16;
    lbfgs_params.max_iterations = 200;
    lbfgs_params.g_epsilon = 0.001;
    lbfgs_params.corrected_cubic_bound =
        grid_map_ && grid_map_->hasQuerySupportHeightProvider();

    if (!solveAllowed(solve_budget_)) return false;
    force_stop_type_=DONT_STOP;
    int result = lbfgs::lbfgs_optimize(variable_num_, q, &final_cost, BsplineOptimizer::costFunctionRefine, NULL, BsplineOptimizer::earlyExit, this, &lbfgs_params);
    if (!solveAllowed(solve_budget_)) return false;
    // L-BFGS restores q on a failed line search; the evaluation callback may
    // still have left cps_ at a rejected trial. Match the existing Rebound
    // numerical recovery once, using the SAME absolute solve budget and the
    // accepted iterate. A support-scoped solve already uses this correction.
    if (result == lbfgs::LBFGSERR_ROUNDING_ERROR &&
        !lbfgs_params.corrected_cubic_bound && force_stop_type_ == DONT_STOP)
    {
      restoreOptimizationVariables(q, variable_num_);
      lbfgs_params.corrected_cubic_bound = true;
      result = lbfgs::lbfgs_optimize(variable_num_, q, &final_cost,
          BsplineOptimizer::costFunctionRefine, NULL, BsplineOptimizer::earlyExit,
          this, &lbfgs_params);
      if (!solveAllowed(solve_budget_)) return false;
    }
    restoreOptimizationVariables(q, variable_num_);
    if (result == lbfgs::LBFGS_CONVERGENCE ||
        result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
        result == lbfgs::LBFGS_ALREADY_MINIMIZED ||
        result == lbfgs::LBFGS_STOP)
    {
      //pass
    }
    else
    {
      last_failure_phase_ = result == lbfgs::LBFGSERR_ROUNDING_ERROR ?
          "failed_refine_linesearch_rounding" :
          "failed_refine_optimizer_" + std::to_string(result);
      RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"),
                   "Solver error while refining: return=%d, %s", result, lbfgs::lbfgs_strerror(result));
      return false;
    }
    return true;
  }

  void BsplineOptimizer::combineCostRebound(const double *x, double *grad, double &f_combine, const int n)
  {

    restoreOptimizationVariables(x, n);

    /* ---------- evaluate cost and gradient ---------- */
    double f_smoothness, f_distance, f_feasibility;

    Eigen::MatrixXd g_smoothness = Eigen::MatrixXd::Zero(3, cps_.size);
    Eigen::MatrixXd g_distance = Eigen::MatrixXd::Zero(3, cps_.size);
    Eigen::MatrixXd g_feasibility = Eigen::MatrixXd::Zero(3, cps_.size);

    calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness);
    calcDistanceCostRebound(cps_.points, f_distance, g_distance, iter_num_, f_smoothness);
    calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility);

    f_combine = lambda1_ * f_smoothness + new_lambda2_ * f_distance + lambda3_ * f_feasibility;
    //printf("origin %f %f %f %f\n", f_smoothness, f_distance, f_feasibility, f_combine);

    Eigen::MatrixXd grad_3D = lambda1_ * g_smoothness + new_lambda2_ * g_distance +
                              lambda3_ * g_feasibility;
    if (!reference_path_samples_.empty() && lambda_reference_ > 0.0)
    {
      Eigen::MatrixXd reference_gradient;
      f_combine += lambda_reference_ * referenceSampleCost(cps_.points, reference_path_samples_, reference_gradient);
      grad_3D += lambda_reference_ * reference_gradient;
    }
    if (lambda_planar_curvature_ > 0.0)
    {
      Eigen::MatrixXd curvature_gradient;
      f_combine += lambda_planar_curvature_ * planarCurvatureCost(cps_.points, preferred_turn_radius_, curvature_gradient);
      grad_3D += lambda_planar_curvature_ * curvature_gradient;
    }
    // Preserve the supplied residual to a bound stair plane as XY changes;
    // otherwise retain SCAN's exact XY-only behavior. Never optimize free Z.
    support_height_coupling_.pullback(grad_3D);
    memcpy(grad, grad_3D.data() + 3 * order_, n * sizeof(grad[0]));
  }

  void BsplineOptimizer::combineCostRefine(const double *x, double *grad, double &f_combine, const int n)
  {

    restoreOptimizationVariables(x, n);

    /* ---------- evaluate cost and gradient ---------- */
    double f_smoothness, f_fitness, f_feasibility;

    Eigen::MatrixXd g_smoothness = Eigen::MatrixXd::Zero(3, cps_.points.cols());
    Eigen::MatrixXd g_fitness = Eigen::MatrixXd::Zero(3, cps_.points.cols());
    Eigen::MatrixXd g_feasibility = Eigen::MatrixXd::Zero(3, cps_.points.cols());

    //time_satrt = ros::Time::now();

    calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness);
    calcFitnessCost(cps_.points, f_fitness, g_fitness);
    calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility);

    /* ---------- convert to solver format...---------- */
    f_combine = lambda1_ * f_smoothness + lambda4_ * f_fitness + lambda3_ * f_feasibility;
    // printf("origin %f %f %f %f\n", f_smoothness, f_fitness, f_feasibility, f_combine);

    Eigen::MatrixXd grad_3D = lambda1_ * g_smoothness + lambda4_ * g_fitness +
                              lambda3_ * g_feasibility;
    if (!reference_path_samples_.empty() && lambda_reference_ > 0.0)
    {
      Eigen::MatrixXd reference_gradient;
      f_combine += lambda_reference_ * referenceSampleCost(cps_.points, reference_path_samples_, reference_gradient);
      grad_3D += lambda_reference_ * reference_gradient;
    }
    if (lambda_planar_curvature_ > 0.0)
    {
      Eigen::MatrixXd curvature_gradient;
      f_combine += lambda_planar_curvature_ * planarCurvatureCost(cps_.points, preferred_turn_radius_, curvature_gradient);
      grad_3D += lambda_planar_curvature_ * curvature_gradient;
    }
    support_height_coupling_.pullback(grad_3D);
    memcpy(grad, grad_3D.data() + 3 * order_, n * sizeof(grad[0]));
  }

} // namespace scan_planner

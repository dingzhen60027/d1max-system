#ifndef _BSPLINE_OPTIMIZER_H_
#define _BSPLINE_OPTIMIZER_H_

#include <Eigen/Eigen>
#include <path_searching/dyn_a_star.h>
#include <bspline_opt/uniform_bspline.h>
#include <bspline_opt/spline_heading_contract.hpp>
#include <bspline_opt/support_height_coupling.hpp>
#include <bspline_opt/soft_clearance.hpp>
#include <plan_env/grid_map.h>
#include <rclcpp/rclcpp.hpp>
#include "bspline_opt/lbfgs.hpp"

// Gradient and elastic band optimization

// Input: a signed distance field and a sequence of points
// Output: the optimized sequence of points
// The format of points: N x 3 matrix, each row is a point
namespace scan_planner
{

  class ControlPoints
  {
  public:
    double clearance;
    int size;
    Eigen::MatrixXd points;
    std::vector<std::vector<Eigen::Vector3d>> base_point; // The point at the start of the direction vector (collision point)
    std::vector<std::vector<Eigen::Vector3d>> direction;  // Direction vector, must be normalized.
    std::vector<bool> flag_temp;                          // A flag that used in many places. Initialize it every time before using it.
    // std::vector<bool> occupancy;

    void resize(const int size_set)
    {
      size = size_set;

      base_point.clear();
      direction.clear();
      flag_temp.clear();
      // occupancy.clear();

      points.resize(3, size_set);
      base_point.resize(size);
      direction.resize(size);
      flag_temp.resize(size);
      // occupancy.resize(size);
    }
  };

  class BsplineOptimizer
  {

  public:
    BsplineOptimizer() {}
    ~BsplineOptimizer() {}

    /* main API */
    void setEnvironment(const GridMap::Ptr &env);
    void setParam(rclcpp::Node *node);
    Eigen::MatrixXd BsplineOptimizeTraj(const Eigen::MatrixXd &points, const double &ts,
                                        const int &cost_function, int max_num_id, int max_time_id);

    /* helper function */

    // required inputs
    void setControlPoints(const Eigen::MatrixXd &points);
    void setBsplineInterval(const double &ts);
    // Set (or clear) once per planning attempt. The callback owns immutable
    // support for that reference; it is sampled once per optimization, never
    // from an LBFGS iteration or a mutable live map.
    void setSupportHeightSampler(SupportHeightSampler sampler) {
      support_height_sampler_ = std::move(sampler);
      support_height_coupling_.reset();
    }
    void setPreviewHeadingContract(const SplineHeadingContract &contract) {
      if(contract.policy!=BodyHeadingPolicy::PathTangent&&!validMeasuredHeadingContract(contract))
        throw std::invalid_argument("invalid frozen optimizer heading");
      heading_contract_=contract;
      if(a_star_)a_star_->setFrozenBodyYaw(contract.policy==BodyHeadingPolicy::HoldHeading?
          std::optional<double>(contract.measured_yaw):std::nullopt);
    }
    void setSolveBudget(const SolveBudget::Ptr &budget) {
      solve_budget_=budget;
      if (a_star_) a_star_->setSolveBudget(budget);
    }
    void setCostFunction(const int &cost_function);
    void setTerminateCond(const int &max_num_id, const int &max_time_id);

    // optional inputs
    void setGuidePath(const vector<Eigen::Vector3d> &guide_pt);
    void setWaypoints(const vector<Eigen::Vector3d> &waypts,
                      const vector<int> &waypt_idx); // N-2 constraints at most

    void optimize();

    Eigen::MatrixXd getControlPoints();

    AStar::Ptr a_star_;
    std::vector<Eigen::Vector3d> ref_pts_;
    // Optional collision-checked local guidance samples (including A* detours),
    // independent of refine ref_pts_. The selected global PCT route stays in FSM.
    std::vector<Eigen::Vector3d> reference_path_samples_;

    std::vector<std::vector<Eigen::Vector3d>> initControlPoints(Eigen::MatrixXd &init_points, bool flag_first_init = true);
    // Explicit cubic interval is required to distinguish the actual trajectory
    // from its control-polygon proxy on a stair support surface. Flat callers
    // and the original two-argument entry retain their existing behavior.
    std::vector<std::vector<Eigen::Vector3d>> initControlPointsWithSpline(
        Eigen::MatrixXd &init_points, double interval, bool flag_first_init = true);
    bool controlPointsInitialized() const { return control_points_initialized_; }
    // A rejected curve has no authority. Keep its actual terminal evidence
    // separate from unknown cells visited during an earlier A-star search.
    const std::string &lastFailurePhase() const { return last_failure_phase_; }
    bool BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts); // must be called after initControlPoints()
    bool BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points, const double ts, Eigen::MatrixXd &optimal_points);
    SoftClearanceReport improveTrajectoryClearance(UniformBspline& accepted,
        const SoftClearanceAdmission& admission,
        const SoftClearanceWorkContext& context = {});
    SoftClearanceOptions clearancePreference() const {
      auto options=soft_clearance_;options.preferred_turn_radius=preferred_turn_radius_;return options;
    }

    inline int getOrder(void) { return order_; }

  private:
    friend struct BsplineOptimizerTestAccess;
    GridMap::Ptr grid_map_;
    SolveBudget::Ptr solve_budget_;
    SupportHeightSampler support_height_sampler_;
    SupportHeightCoupling support_height_coupling_;
    bool coupledCurveWithinSupport(UniformBspline& curve,
        const SupportHeightCoupling& coupling, const SolveBudget::Ptr& budget) const;
    void restoreOptimizationVariables(const double* variables, int count) {
      memcpy(cps_.points.data() + 3 * order_, variables, count * sizeof(double));
      support_height_coupling_.apply(cps_.points);
    }
    int queryOccupancy(const Eigen::Vector3d &p,double yaw) {
      // The caller separately reports cancellation/deadline, never an invented
      // obstacle witness. Fail-closed here also stops LBFGS line searches.
      if (!solveAllowed(solve_budget_)) { force_stop_type_=STOP_FOR_ERROR; return 1; }
      return grid_map_->getPlanningInflateOccupancy(p,
          heading_contract_.policy==BodyHeadingPolicy::HoldHeading?heading_contract_.measured_yaw:yaw);
    }
    bool control_points_initialized_{false};
    bool use_actual_stair_curve_{false};
    bool assignReboundDirections(const std::vector<Eigen::Vector3d>& path,
        std::pair<int, int> collision, std::pair<int, int> coverage);
    bool actualStairCurveClear(const Eigen::MatrixXd &points);
    std::vector<std::vector<Eigen::Vector3d>> initControlPointsImpl(
        Eigen::MatrixXd &init_points, bool flag_first_init);
    std::string last_failure_phase_;
    SplineHeadingContract heading_contract_;

    enum FORCE_STOP_OPTIMIZE_TYPE
    {
      DONT_STOP,
      STOP_FOR_REBOUND,
      STOP_FOR_ERROR
    } force_stop_type_;

    // main input
    // Eigen::MatrixXd control_points_;     // B-spline control points, N x dim
    double bspline_interval_; // B-spline knot span
    Eigen::Vector3d end_pt_;  // end of the trajectory
    // int             dim_;                // dimension of the B-spline
    //
    vector<Eigen::Vector3d> guide_pts_; // geometric guiding path points, N-6
    vector<Eigen::Vector3d> waypoints_; // waypts constraints
    vector<int> waypt_idx_;             // waypts constraints index
                                        //
    int max_num_id_, max_time_id_;      // stopping criteria
    int cost_function_;                 // used to determine objective function
    double start_time_;                 // global time for moving obstacles

    /* optimization parameters */
    int order_;                    // bspline degree
    double lambda1_;               // jerk smoothness weight
    double lambda2_, new_lambda2_; // distance weight
    double lambda3_;               // feasibility weight
    double lambda4_;               // curve fitting
    double lambda_reference_{0.0};
    double lambda_planar_curvature_{0.0};
    double preferred_turn_radius_{1.0};
    SoftClearanceOptions soft_clearance_;
    int a;
    //
    double dist0_;             // safe distance
    double max_vel_, max_acc_; // dynamic limits

    int variable_num_;              // optimization variables
    int iter_num_;                  // iteration of the solver
    Eigen::VectorXd best_variable_; //
    double min_cost_;               //

    ControlPoints cps_;

    /* cost function */
    /* calculate each part of cost function with control points q as input */

    static double costFunction(const std::vector<double> &x, std::vector<double> &grad, void *func_data);
    void combineCost(const std::vector<double> &x, vector<double> &grad, double &cost);

    // q contains all control points
    void calcSmoothnessCost(const Eigen::MatrixXd &q, double &cost,
                            Eigen::MatrixXd &gradient, bool falg_use_jerk = true);
    void calcFeasibilityCost(const Eigen::MatrixXd &q, double &cost,
                             Eigen::MatrixXd &gradient);
    void calcDistanceCostRebound(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient, int iter_num, double smoothness_cost);
    void calcFitnessCost(const Eigen::MatrixXd &q, double &cost, Eigen::MatrixXd &gradient);
    bool check_collision_and_rebound(void);
    double estimateSegmentYaw(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    double estimateControlPointYaw(const Eigen::MatrixXd &q, int id) const;
    void recordSearchFailure(ASTAR_RET result);
    void recordQueryFailure(int state);

    static int earlyExit(void *func_data, const double *x, const double *g, const double fx, const double xnorm, const double gnorm, const double step, int n, int k, int ls);
    static double costFunctionRebound(void *func_data, const double *x, double *grad, const int n);
    static double costFunctionRefine(void *func_data, const double *x, double *grad, const int n);

    bool rebound_optimize();
    bool refine_optimize();
    void combineCostRebound(const double *x, double *grad, double &f_combine, const int n);
    void combineCostRefine(const double *x, double *grad, double &f_combine, const int n);

    /* for benchmark evaluation only */
  public:
    typedef unique_ptr<BsplineOptimizer> Ptr;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace scan_planner
#endif

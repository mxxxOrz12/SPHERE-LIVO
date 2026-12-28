/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef VIO_H_
#define VIO_H_

#include "voxel_map.h"
#include "feature.h"
#include <opencv2/imgproc/imgproc_c.h>
#include <pcl/filters/voxel_grid.h>
#include <set>
#include <unordered_set>
#include <vikit/math_utils.h>
#include <vikit/robust_cost.h>
#include <vikit/vision.h>
#include <vikit/pinhole_camera.h>
#include "sphere_constants.h"
#include "wide_fisheye_camera.h"
#include "spherical_appearance.h"
#include "camera_time_compensation.h"

struct SubSparseMap
{
  vector<float> propa_errors;
  vector<float> errors;
  vector<vector<float>> warp_patch;
  vector<int> search_levels;
  vector<VisualPoint *> voxel_points;
  vector<double> inv_expo_list;
  vector<pointWithVar> add_from_voxel_map;

  SubSparseMap()
  {
    propa_errors.reserve(SIZE_LARGE);
    errors.reserve(SIZE_LARGE);
    warp_patch.reserve(SIZE_LARGE);
    search_levels.reserve(SIZE_LARGE);
    voxel_points.reserve(SIZE_LARGE);
    inv_expo_list.reserve(SIZE_LARGE);
    add_from_voxel_map.reserve(SIZE_SMALL);
  };

  void reset()
  {
    propa_errors.clear();
    errors.clear();
    warp_patch.clear();
    search_levels.clear();
    voxel_points.clear();
    inv_expo_list.clear();
    add_from_voxel_map.clear();
  }
};

class Warp
{
public:
  Matrix2d A_cur_ref;
  int search_level;
  Warp(int level, Matrix2d warp_matrix) : search_level(level), A_cur_ref(warp_matrix) {}
  ~Warp() {}
};

class VOXEL_POINTS
{
public:
  std::vector<VisualPoint *> voxel_points;
  int count;
  VOXEL_POINTS(int num) : count(num) {}
  ~VOXEL_POINTS() 
  { 
    for (VisualPoint* vp : voxel_points) 
    {
      if (vp != nullptr) { delete vp; vp = nullptr; }
    }
  }
};

// A photometric patch sampled at equal angular steps on the viewing sphere.
// Each ray is intersected with the local LiDAR plane and stored in world
// coordinates, so any calibrated camera can observe the same map patch.
struct SphericalPatchPoint
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  V3D center_w;
  VOXEL_LOCATION map_key = VOXEL_LOCATION(0, 0, 0);
  V3D normal_w;
  V3D geometry_origin_w;               // camera center when the patch was created
  std::vector<V3D> patch_world;        // ray-plane intersections in world coordinates
  std::vector<float> intensity;        // canonical brightness of each sample
  std::vector<double> range_variance;  // LiDAR plane uncertainty along each ray
  // Extra appearances from other viewing directions (multi_view_appearance);
  // the samples above stay fixed, only their reference intensities differ.
  std::vector<SphericalAppearance> extra_views;
  // Reference intensities of a view: -1 is the insertion appearance.
  const std::vector<float> &reference(int view) const
  { return view < 0 || view >= static_cast<int>(extra_views.size()) ? intensity : extra_views[view].intensity; }
};

struct SphericalVisualMap
{
  std::unordered_map<VOXEL_LOCATION, std::shared_ptr<SphericalPatchPoint>> voxels;
  std::deque<VOXEL_LOCATION> insertion_order;
  size_t max_points = 15000;
};

struct SphericalObservation
{
  std::shared_ptr<SphericalPatchPoint> point;
  double score = 0.0;
  MD(6, 6) posterior_information = MD(6, 6)::Zero();
  Eigen::Matrix<double,6,2> brightness_coupling = Eigen::Matrix<double,6,2>::Zero();
  Eigen::Matrix2d brightness_information = Eigen::Matrix2d::Zero();
  int view = -1; // reference appearance used for this frame (see SphericalPatchPoint::reference)
};

// A fixed support set for trial evaluation. No trial may refit brightness,
// change weights, or drop an inconvenient point to manufacture a lower cost.
struct SphericalCostPatch
{
  std::shared_ptr<const SphericalPatchPoint> point;
  double gain = 1.0, bias = 0.0;
  std::vector<double> sample_weights;
  int view = -1;
  double reference_cost = -1.0; // cost at the pose where the support was frozen
};

class VIOManager
{
public:
  int grid_size;
  vk::AbstractCamera *cam;
  vk::PinholeCamera *pinhole_cam;
  StatesGroup *state;
  StatesGroup *state_propagat;
  M3D Rli, Rci, Rcl, Rcw, Jdphi_dR, Jdp_dt, Jdp_dR;
  V3D Pli, Pci, Pcl, Pcw;
  vector<int> grid_num;
  vector<int> map_index;
  vector<int> border_flag;
  vector<int> update_flag;
  vector<float> map_dist;
  vector<float> scan_value;
  vector<float> patch_buffer;
  bool normal_en, inverse_composition_en, exposure_estimate_en, raycast_en, has_ref_patch_cache;
  bool ncc_en = false, colmap_output_en = false;

  int width, height, grid_n_width, grid_n_height, length;
  double image_resize_factor;
  double fx, fy, cx, cy;
  int patch_pyrimid_level, patch_size, patch_size_total, patch_size_half, border, warp_len;
  int max_iterations, total_points;

  double img_point_cov, outlier_threshold, ncc_thre;
  
  SubSparseMap *visual_submap;
  std::vector<std::vector<V3D>> rays_with_sample_points;

  double compute_jacobian_time, update_ekf_time;
  double ave_total = 0;
  // double ave_build_residual_time = 0;
  // double ave_ekf_time = 0;

  int frame_count = 0;
  bool plot_flag;

  Matrix<double, DIM_STATE, DIM_STATE> G, H_T_H;
  MatrixXd K, H_sub_inv;

  ofstream fout_camera, fout_colmap;
  unordered_map<VOXEL_LOCATION, VOXEL_POINTS *> feat_map;
  std::shared_ptr<SphericalVisualMap> spherical_map;
  // Set in initializeVIO when the camera is a sphere::WideFisheyeCamera.
  // Null keeps the depth test (z > kMinDepth) and the normalized-plane Jacobian.
  const sphere::WideFisheyeCamera *wide_cam = nullptr;
  // Spherical-path visibility: depth test, or range plus the calibrated
  // incidence cone for lenses that may exceed 180 degrees.
  bool sphericalHidden(const V3D &pc) const
  { return wide_cam ? !wide_cam->inCone(pc, sphere::kMinDepth) : pc.z() <= sphere::kMinDepth; }
  std::vector<SphericalObservation> spherical_candidates;
  std::vector<SphericalObservation> spherical_selected;
  cv::Mat spherical_gray;
  bool spherical_geometry_support_en = true;
  // Ablation only: false linearizes photometric residuals with the pinhole
  // projection Jacobian (f/z), ignoring the fisheye model, as FAST-LIVO2 and
  // Omni-LIVO do. True uses the Jacobian of the actual camera projection.
  bool fisheye_jacobian_en = true;
  // Keep extra reference appearances from other viewing directions and match
  // each observation against the closest one (default off).
  bool multi_view_appearance_en = false;
  // Capture-time compensation: this camera's image was taken dt seconds after
  // the state time. Folds the body motion over dt into the IMU-to-camera
  // extrinsic used for this frame (see camera_time_compensation.h); dt = 0
  // restores the calibrated extrinsic.
  void setCaptureTimeOffset(double dt, const V3D &omega_b, const V3D &v_w, const M3D &R_wb);
  M3D Rci_calibrated = M3D::Identity();
  V3D Pci_calibrated = V3D::Zero();
  double capture_time_offset = 0.0;
  int chooseAppearanceView(const SphericalPatchPoint &patch, const V3D &camera_origin_w) const
  {
    return multi_view_appearance_en
               ? sphere::selectAppearanceView(patch.center_w, patch.geometry_origin_w, patch.extra_views, camera_origin_w)
               : -1;
  }
  // After a committed update: store appearances of this frame's selected
  // patches seen from new directions. Returns the number of snapshots written.
  int updateSphericalAppearances();
  bool spherical_brightness_en = true;
  double spherical_min_zncc = 0.8;
  const std::vector<PointToPlane> *spherical_plane_associations = nullptr;
  int spherical_geometry_rejections = 0;
  int spherical_brightness_fit_rejections = 0, spherical_brightness_bound_fits = 0;
  // Camera brightness maps raw intensity to the canonical scale of the map.
  // It stays at identity when the brightness model is disabled.
  double spherical_brightness_gain = 1.0, spherical_brightness_bias = 0.0;
  double spherical_brightness_prior_gain = 1.0, spherical_brightness_prior_bias = 0.0;
  double spherical_fitted_brightness_gain = 1.0, spherical_fitted_brightness_bias = 0.0;
  // Keep the camera brightness as a pure exposure ratio (default off). The
  // least-squares gain shrinks from frame to frame and with it the contrast of
  // the map, until the images hardly constrain the pose.
  bool exposure_scale_en = false;
  double spherical_exposure_gain = 1.0;
  void commitSphericalBrightness()
  {
    spherical_brightness_gain = exposure_scale_en ? spherical_exposure_gain : spherical_fitted_brightness_gain;
    spherical_brightness_bias = exposure_scale_en ? 0.0 : spherical_fitted_brightness_bias;
  }
  bool spherical_cache_information = false;
  MD(6,6) spherical_selection_factor = MD(6,6)::Zero();
  unordered_map<VOXEL_LOCATION, int> sub_feat_map; 
  unordered_map<int, Warp *> warp_map;
  vector<VisualPoint *> retrieve_voxel_points;
  vector<pointWithVar> append_voxel_points;
  FramePtr new_frame_;
  cv::Mat img_cp, img_rgb, img_test;

  enum CellType
  {
    TYPE_MAP = 1,
    TYPE_POINTCLOUD,
    TYPE_UNKNOWN
  };

  VIOManager();
  ~VIOManager();
  void updateStateInverse(cv::Mat img, int level);
  void updateState(cv::Mat img, int level);
  void processFrame(cv::Mat &img, vector<pointWithVar> &pg, const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &feat_map, double img_time);
  void prepareSphericalFrame(const cv::Mat &img, const vector<pointWithVar> &points,
                             bool information_selection, const MD(6, 6) *posterior_factor,
                             const std::vector<std::shared_ptr<SphericalPatchPoint>> &temporal_seeds,
                             size_t prefit_count);
  void linearizeSpherical(MD(6, 6) &information, MD(6, 1) &gradient, double &cost, int &valid_patches,
                          std::vector<SphericalCostPatch> *fixed_support = nullptr);
  // record_reference stores each patch cost for later calls with keep_partial_support_en.
  bool evaluateSphericalCost(const StatesGroup &pose, std::vector<SphericalCostPatch> &support, double &cost,
                             bool fitted_brightness = false, bool record_reference = false) const;
  // Off: one sample that leaves the image rejects the whole trial, and with it
  // the visual update of the frame, mostly during fast turns. On: such a patch
  // keeps the cost it had, neither for nor against the step; the trial is still
  // rejected when more than sphere::kMaxHiddenPatchRatio of the patches left.
  bool keep_partial_support_en = false;
  void insertSphericalMapPoints(const vector<pointWithVar> &points, int budget);
  // Photometric Huber threshold: two standard deviations of image noise.
  double photometricHuber() const { return sphere::kPhotometricHuber; }
  void retrieveFromVisualSparseMap(cv::Mat img, vector<pointWithVar> &pg, const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &plane_map);
  void generateVisualMapPoints(cv::Mat img, vector<pointWithVar> &pg);
  void setImuToLidarExtrinsic(const V3D &transl, const M3D &rot);
  void setLidarToCameraExtrinsic(vector<double> &R, vector<double> &P);
  void initializeVIO();
  void getImagePatch(cv::Mat img, V2D pc, float *patch_tmp, int level);
  void computeProjectionJacobian(V3D p, MD(2, 3) & J);
  void computeJacobianAndUpdateEKF(cv::Mat img);
  void resetGrid();
  void updateVisualMapPoints(cv::Mat img);
  void getWarpMatrixAffine(const vk::AbstractCamera &cam, const Vector2d &px_ref, const Vector3d &f_ref, const double depth_ref, const SE3 &T_cur_ref,
                           const int level_ref, 
                           const int pyramid_level, const int halfpatch_size, Matrix2d &A_cur_ref);
  void getWarpMatrixAffineHomography(const vk::AbstractCamera &cam, const V2D &px_ref,
                                     const V3D &xyz_ref, const V3D &normal_ref, const SE3 &T_cur_ref, const int level_ref, Matrix2d &A_cur_ref);
  void warpAffine(const Matrix2d &A_cur_ref, const cv::Mat &img_ref, const Vector2d &px_ref, const int level_ref, const int search_level,
                  const int pyramid_level, const int halfpatch_size, float *patch);
  void insertPointIntoVoxelMap(VisualPoint *pt_new);
  void plotTrackedPoints();
  void updateFrameState(StatesGroup state);
  void projectPatchFromRefToCur(const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &plane_map);
  void updateReferencePatch(const unordered_map<VOXEL_LOCATION, VoxelOctoTree *> &plane_map);
  void precomputeReferencePatches(int level);
  void dumpDataForColmap();
  double calculateNCC(float *ref_patch, float *cur_patch, int patch_size);
  int getBestSearchLevel(const Matrix2d &A_cur_ref, const int max_level);
  V3F getInterpolatedPixel(cv::Mat img, V2D pc);
  
  // void resetRvizDisplay();
  // deque<VisualPoint *> map_cur_frame;
  // deque<VisualPoint *> sub_map_ray;
  // deque<VisualPoint *> sub_map_ray_fov;
  // deque<VisualPoint *> visual_sub_map_cur;
  // deque<VisualPoint *> visual_converged_point;
  // std::vector<std::vector<V3D>> sample_points;

  // PointCloudXYZI::Ptr pg_down;
  // pcl::VoxelGrid<PointType> downSizeFilter;
};
typedef std::shared_ptr<VIOManager> VIOManagerPtr;

#endif // VIO_H_

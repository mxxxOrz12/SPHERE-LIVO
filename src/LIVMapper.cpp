/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include "LIVMapper.h"
#include "sphere_constants.h"
#include "visual_update_guard.h"
#include "spherical_brightness_model.h"
#include "spherical_information_selector.h"
#include "schmidt_pose_update.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>

namespace
{
// Images buffered per camera and complete rig groups awaiting processing.
constexpr size_t kImageQueueLength = 30;
}

LIVMapper::LIVMapper(ros::NodeHandle &nh)
    : extT(0, 0, 0),
      extR(M3D::Identity())
{
  extrinT.assign(3, 0.0);
  extrinR.assign(9, 0.0);
  cameraextrinT.assign(3, 0.0);
  cameraextrinR.assign(9, 0.0);

  p_pre.reset(new Preprocess());
  p_imu.reset(new ImuProcess());

  readParameters(nh);
  VoxelMapConfig voxel_config;
  loadVoxelConfig(nh, voxel_config);

  visual_sub_map.reset(new PointCloudXYZI());
  feats_undistort.reset(new PointCloudXYZI());
  feats_down_body.reset(new PointCloudXYZI());
  feats_down_world.reset(new PointCloudXYZI());
  pcl_w_wait_pub.reset(new PointCloudXYZI());
  pcl_wait_pub.reset(new PointCloudXYZI());
  pcl_wait_save.reset(new PointCloudXYZRGB());
  pcl_wait_save_intensity.reset(new PointCloudXYZI());
  voxelmap_manager.reset(new VoxelMapManager(voxel_config, voxel_map));
  vio_manager.reset(new VIOManager());
  camera_vios.push_back(vio_manager);
  root_dir = ROOT_DIR;
  initializeFiles();
  initializeComponents();
  path.header.stamp = ros::Time::now();
  path.header.frame_id = "camera_init";
}

LIVMapper::~LIVMapper() {}

void LIVMapper::readParameters(ros::NodeHandle &nh)
{
  nh.param<string>("common/lid_topic", lid_topic, "/livox/lidar");
  nh.param<string>("common/imu_topic", imu_topic, "/livox/imu");
  nh.param<bool>("common/ros_driver_bug_fix", ros_driver_fix_en, false);
  nh.param<int>("common/img_en", img_en, 1);
  nh.param<int>("common/lidar_en", lidar_en, 1);
  nh.param<string>("common/img_topic", img_topic, "/left_camera/image");
  nh.param<bool>("multi_fisheye/enabled", multi_fisheye_en, false);
  // SPHERE-LIVO method parameters, shared by every dataset (config/sphere_method.yaml).
  // Fixed constants are in include/sphere_constants.h.
  nh.param<bool>("innovations/spherical_patch", spherical_patch_en, false);
  nh.param<bool>("innovations/shared_spherical_map", shared_spherical_map_en, true);
  nh.param<bool>("innovations/spherical_geometry_support", spherical_geometry_support_en, true);
  nh.param<bool>("innovations/spherical_shared_brightness", spherical_brightness_en, true);
  nh.param<bool>("innovations/information_selection", information_selection_en, true);
  nh.param<double>("innovations/spherical_min_zncc", spherical_min_zncc, 0.8);
  nh.param<int>("innovations/max_active_cameras", max_active_cameras, 2);
  nh.param<int>("innovations/total_patch_budget", total_patch_budget, 120);
  nh.param<int>("innovations/spherical_map_max_points", spherical_map_max_points, 15000);
  nh.param<bool>("innovations/fisheye_jacobian", fisheye_jacobian_en, true);
  nh.param<bool>("innovations/multi_view_appearance", multi_view_appearance_en, false);
  nh.param<bool>("innovations/visual_pose_only", visual_pose_only_en, false);
  nh.param<bool>("innovations/exposure_scale", exposure_scale_en, false);
  nh.param<bool>("innovations/keep_partial_support", keep_partial_support_en, false);
  {
    // Earlier experimental switches no longer exist; never ignore them silently.
    static const std::set<std::string> supported = {
        "spherical_patch", "shared_spherical_map", "spherical_geometry_support",
        "spherical_shared_brightness", "information_selection", "spherical_min_zncc",
        "max_active_cameras", "total_patch_budget", "spherical_map_max_points", "fisheye_jacobian",
        "multi_view_appearance", "visual_pose_only", "exposure_scale", "keep_partial_support"};
    XmlRpc::XmlRpcValue innovations;
    if (nh.getParam("innovations", innovations) && innovations.getType() == XmlRpc::XmlRpcValue::TypeStruct)
      for (auto it = innovations.begin(); it != innovations.end(); ++it)
        if (!supported.count(it->first))
          throw std::runtime_error("Unsupported parameter innovations/" + it->first +
                                   "; see config/sphere_method.yaml");
  }
  if (spherical_patch_en && (!multi_fisheye_en || max_active_cameras < 1 || total_patch_budget < 1 ||
      spherical_map_max_points < 1 || (spherical_brightness_en && max_active_cameras > 3)))
    throw std::runtime_error("Invalid SPHERE-LIVO configuration: requires multi_fisheye, positive budgets "
                             "and at most three active cameras with the brightness model");
  if (!std::isfinite(spherical_min_zncc) || spherical_min_zncc > 1.0)
    throw std::runtime_error("spherical_min_zncc must be finite and <= 1");
  if (multi_fisheye_en)
  {
    nh.param<int>("multi_fisheye/camera_count", camera_count, 3);
    nh.param<double>("multi_fisheye/sync_tolerance", camera_sync_tolerance, 0.005);
    nh.param<bool>("multi_fisheye/compressed_images", compressed_images, false);
    nh.param<int>("multi_fisheye/frame_stride", camera_frame_stride, 1);
    nh.param<int>("multi_fisheye/frame_phase", camera_frame_phase, 0);
    nh.param<bool>("multi_fisheye/time_compensation", camera_time_compensation_en, false);
    // One camera is allowed for the single-camera ablation (config/ablation/single_camera.yaml).
    if (camera_count < 1 || camera_count > 6 || camera_sync_tolerance <= 0.0 || camera_frame_stride < 1)
      throw std::runtime_error("multi_fisheye requires 1-6 cameras, positive sync_tolerance and frame_stride >= 1");
    for (int i = 0; i < camera_count; ++i)
    {
      const std::string ns = "multi_fisheye/cam" + std::to_string(i);
      std::string topic;
      std::vector<double> rotation, translation;
      if (!nh.getParam(ns + "/img_topic", topic) ||
          !nh.getParam(ns + "/Rcl", rotation) ||
          !nh.getParam(ns + "/Pcl", translation) ||
          topic.empty() || rotation.size() != 9 || translation.size() != 3)
        throw std::runtime_error("Missing multi_fisheye camera topic or valid Rcl/Pcl: " + ns);
      std::string model;
      int width = 0, height = 0;
      double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0, scale = 0.0;
      if (!nh.getParam(ns + "/cam_model", model) ||
          (model != "EquidistantCamera" && model != "WideFisheyeCamera" && model != "Pinhole") ||
          !nh.getParam(ns + "/cam_width", width) || width <= 0 ||
          !nh.getParam(ns + "/cam_height", height) || height <= 0 ||
          !nh.getParam(ns + "/cam_fx", fx) || !std::isfinite(fx) || fx <= 0.0 ||
          !nh.getParam(ns + "/cam_fy", fy) || !std::isfinite(fy) || fy <= 0.0 ||
          !nh.getParam(ns + "/cam_cx", cx) || cx < 0.0 || cx >= width ||
          !nh.getParam(ns + "/cam_cy", cy) || cy < 0.0 || cy >= height ||
          !nh.getParam(ns + "/scale", scale) || !std::isfinite(scale) || scale <= 0.0)
        throw std::runtime_error("Invalid camera calibration: " + ns);
      WideCameraConfig wide;
      int coefficient_index = 0;
      // Pinhole: OpenCV radial-tangential coefficients k1, k2, p1, p2, named as in vikit.
      const std::vector<std::string> coefficients = model == "Pinhole" ?
          std::vector<std::string>{"cam_d0", "cam_d1", "cam_d2", "cam_d3"} :
          std::vector<std::string>{"k1", "k2", "k3", "k4"};
      for (const std::string &coefficient : coefficients)
      {
        double value = 0.0;
        if (!nh.getParam(ns + "/" + coefficient, value) || !std::isfinite(value))
          throw std::runtime_error("Missing or invalid distortion coefficient: " + ns + "/" + coefficient);
        wide.k[coefficient_index++] = value;
      }
      if (model == "WideFisheyeCamera")
      {
        // Incidence is measured from the optical axis; values above 90 degrees
        // mean the lens sees behind its image plane (field of view > 180 deg).
        if (!nh.getParam(ns + "/max_incidence_deg", wide.max_incidence_deg) ||
            !std::isfinite(wide.max_incidence_deg) || wide.max_incidence_deg <= 0.0 ||
            wide.max_incidence_deg >= 180.0)
          throw std::runtime_error("WideFisheyeCamera requires max_incidence_deg in (0, 180): " + ns);
        if (!spherical_patch_en)
          throw std::runtime_error("WideFisheyeCamera is supported only with innovations/spherical_patch: " + ns);
        wide.enabled = true;
        wide.width = width; wide.height = height; wide.scale = scale;
        wide.fx = fx; wide.fy = fy; wide.cx = cx; wide.cy = cy;
      }
      wide_camera_configs.push_back(wide);
      M3D Rcl;
      Rcl << MAT_FROM_ARRAY(rotation);
      if (!Rcl.allFinite() || (Rcl.transpose() * Rcl - M3D::Identity()).norm() > 0.05 ||
          std::abs(Rcl.determinant() - 1.0) > 0.05 ||
          !std::all_of(translation.begin(), translation.end(), [](double value) { return std::isfinite(value); }))
        throw std::runtime_error("Invalid camera extrinsic transform: " + ns);
      if (std::find(camera_topics.begin(), camera_topics.end(), topic) != camera_topics.end())
        throw std::runtime_error("Duplicate multi_fisheye image topic: " + topic);
      camera_topics.push_back(topic);
      camera_extrinsics_R.push_back(rotation);
      camera_extrinsics_T.push_back(translation);
    }
    last_camera_timestamps.assign(camera_count, -1.0);
    camera_frame_buffers.resize(camera_count);
    img_topic = camera_topics.front();
  }

  nh.param<bool>("vio/normal_en", normal_en, true);
  nh.param<bool>("vio/inverse_composition_en", inverse_composition_en, false);
  nh.param<int>("vio/max_iterations", max_iterations, 5);
  nh.param<double>("vio/img_point_cov", IMG_POINT_COV, 100);
  nh.param<bool>("vio/raycast_en", raycast_en, false);
  nh.param<bool>("vio/exposure_estimate_en", exposure_estimate_en, true);
  nh.param<double>("vio/inv_expo_cov", inv_expo_cov, 0.2);
  nh.param<int>("vio/grid_size", grid_size, 5);
  nh.param<int>("vio/grid_n_height", grid_n_height, 17);
  nh.param<int>("vio/patch_pyrimid_level", patch_pyrimid_level, 3);
  nh.param<int>("vio/patch_size", patch_size, 8);
  nh.param<double>("vio/outlier_threshold", outlier_threshold, 1000);

  nh.param<double>("time_offset/exposure_time_init", exposure_time_init, 0.0);
  nh.param<double>("time_offset/img_time_offset", img_time_offset, 0.0);
  nh.param<double>("time_offset/imu_time_offset", imu_time_offset, 0.0);
  nh.param<double>("time_offset/lidar_time_offset", lidar_time_offset, 0.0);
  nh.param<bool>("uav/imu_rate_odom", imu_prop_enable, false);
  nh.param<bool>("uav/gravity_align_en", gravity_align_en, false);

  nh.param<string>("evo/seq_name", seq_name, "01");
  nh.param<bool>("evo/pose_output_en", pose_output_en, false);
  nh.param<double>("imu/gyr_cov", gyr_cov, 1.0);
  nh.param<double>("imu/acc_cov", acc_cov, 1.0);
  nh.param<int>("imu/imu_int_frame", imu_int_frame, 3);
  nh.param<double>("imu/init_acc_sigma", init_acc_sigma, 0.0031622776601683794);
  if (!std::isfinite(init_acc_sigma) || init_acc_sigma <= 0.0)
    throw std::runtime_error("imu/init_acc_sigma must be positive (m/s^2)");
  nh.param<bool>("imu/imu_en", imu_en, false);
  nh.param<bool>("imu/gravity_est_en", gravity_est_en, true);
  nh.param<bool>("imu/ba_bg_est_en", ba_bg_est_en, true);

  nh.param<double>("preprocess/blind", p_pre->blind, 0.01);
  nh.param<double>("preprocess/filter_size_surf", filter_size_surf_min, 0.5);
  nh.param<bool>("preprocess/hilti_en", hilti_en, false);
  if (multi_fisheye_en && (camera_frame_phase < 0 || camera_frame_phase >= (hilti_en ? 4 : camera_frame_stride)))
    throw std::runtime_error("multi_fisheye/frame_phase must be in [0, frame_stride)");
  nh.param<int>("preprocess/lidar_type", p_pre->lidar_type, AVIA);
  nh.param<int>("preprocess/scan_line", p_pre->N_SCANS, 6);
  nh.param<int>("preprocess/point_filter_num", p_pre->point_filter_num, 3);
  {
    // Unit of the Velodyne per-point time field: 0 s, 1 ms, 2 us (default), 3 ns.
    int timestamp_unit = 2;
    nh.param<int>("preprocess/timestamp_unit", timestamp_unit, 2);
    static const double per_ms[] = {1e-3, 1.0, 1e3, 1e6};
    if (timestamp_unit < 0 || timestamp_unit > 3)
      throw std::runtime_error("preprocess/timestamp_unit must be 0 (s), 1 (ms), 2 (us) or 3 (ns)");
    p_pre->velodyne_time_per_ms = per_ms[timestamp_unit];
  }
  nh.param<bool>("preprocess/feature_extract_enabled", p_pre->feature_enabled, false);

  nh.param<int>("pcd_save/interval", pcd_save_interval, -1);
  nh.param<bool>("pcd_save/pcd_save_en", pcd_save_en, false);
  nh.param<int>("pcd_save/type", pcd_save_type, 0);
  nh.param<bool>("image_save/img_save_en", img_save_en, false);
  nh.param<int>("image_save/interval", img_save_interval, 1);

  nh.param<bool>("pcd_save/colmap_output_en", colmap_output_en, false);
  if (multi_fisheye_en && colmap_output_en)
    throw std::runtime_error("COLMAP export assumes a pinhole camera; disable it for multi_fisheye");
  nh.param<double>("pcd_save/filter_size_pcd", filter_size_pcd, 0.5);
  nh.param<vector<double>>("extrin_calib/extrinsic_T", extrinT, vector<double>());
  nh.param<vector<double>>("extrin_calib/extrinsic_R", extrinR, vector<double>());
  nh.param<vector<double>>("extrin_calib/Pcl", cameraextrinT, vector<double>());
  nh.param<vector<double>>("extrin_calib/Rcl", cameraextrinR, vector<double>());
  nh.param<double>("debug/plot_time", plot_time, -10);
  nh.param<int>("debug/frame_cnt", frame_cnt, 6);
  nh.param<bool>("debug/patch_dump", patch_dump_en, false);

  nh.param<double>("publish/blind_rgb_points", blind_rgb_points, 0.01);
  nh.param<int>("publish/pub_scan_num", pub_scan_num, 1);
  nh.param<bool>("publish/pub_effect_point_en", pub_effect_point_en, false);
  nh.param<bool>("publish/dense_map_en", dense_map_en, false);

  p_pre->blind_sqr = p_pre->blind * p_pre->blind;
}

void LIVMapper::initializeComponents() 
{
  downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
  extT << VEC_FROM_ARRAY(extrinT);
  extR << MAT_FROM_ARRAY(extrinR);

  voxelmap_manager->extT_ << VEC_FROM_ARRAY(extrinT);
  voxelmap_manager->extR_ << MAT_FROM_ARRAY(extrinR);

  for (int i = 0; i < camera_count; ++i)
  {
    if (i > 0) camera_vios.emplace_back(new VIOManager());
    VIOManagerPtr manager = camera_vios[i];
    const std::string camera_ns = multi_fisheye_en ?
        "multi_fisheye/cam" + std::to_string(i) : "laserMapping";
    if (multi_fisheye_en && i < static_cast<int>(wide_camera_configs.size()) &&
        wide_camera_configs[i].enabled)
    {
      const WideCameraConfig &c = wide_camera_configs[i];
      if (!fisheye_jacobian_en && c.max_incidence_deg >= 90.0)
        throw std::runtime_error("innovations/fisheye_jacobian: false (pinhole Jacobian) needs max_incidence_deg < 90: " +
                                 camera_ns);
      auto *wide = new sphere::WideFisheyeCamera(c.width, c.height, c.scale, c.fx, c.fy, c.cx, c.cy,
                                                 c.k[0], c.k[1], c.k[2], c.k[3], c.max_incidence_deg);
      if (!wide->valid())
      {
        delete wide;
        throw std::runtime_error("WideFisheyeCamera polynomial is not monotonic up to max_incidence_deg: " +
                                 camera_ns);
      }
      manager->cam = wide;
    }
    else if (!vk::camera_loader::loadFromRosNs(camera_ns, manager->cam))
      throw std::runtime_error("Camera model not correctly specified: " + camera_ns);
    manager->grid_size = grid_size;
    manager->patch_size = patch_size;
    manager->outlier_threshold = outlier_threshold;
    manager->setImuToLidarExtrinsic(extT, extR);
    if (multi_fisheye_en)
      manager->setLidarToCameraExtrinsic(camera_extrinsics_R[i], camera_extrinsics_T[i]);
    else
      manager->setLidarToCameraExtrinsic(cameraextrinR, cameraextrinT);
    manager->state = &_state;
    manager->state_propagat = &state_propagat;
    manager->max_iterations = max_iterations;
    manager->img_point_cov = IMG_POINT_COV;
    manager->normal_en = normal_en;
    manager->inverse_composition_en = inverse_composition_en;
    manager->raycast_en = raycast_en;
    manager->grid_n_width = grid_n_width;
    manager->grid_n_height = grid_n_height;
    manager->patch_pyrimid_level = patch_pyrimid_level;
    // The original 19-state filter has only one exposure variable. Multiple
    // cameras therefore require fixed, calibrated exposure in this baseline.
    manager->exposure_estimate_en = multi_fisheye_en ? false : exposure_estimate_en;
    manager->colmap_output_en = (i == 0) && colmap_output_en;
    manager->initializeVIO();
    manager->spherical_map->max_points = static_cast<size_t>(spherical_map_max_points);
    manager->spherical_geometry_support_en = spherical_geometry_support_en;
    manager->fisheye_jacobian_en = fisheye_jacobian_en;
    manager->multi_view_appearance_en = multi_view_appearance_en;
    manager->exposure_scale_en = exposure_scale_en;
    manager->keep_partial_support_en = keep_partial_support_en;
    manager->spherical_brightness_en = spherical_brightness_en;
    manager->spherical_min_zncc = spherical_min_zncc;
    if (i > 0 && spherical_patch_en && shared_spherical_map_en)
      manager->spherical_map = camera_vios[0]->spherical_map;
  }

  p_imu->set_extrinsic(extT, extR);
  p_imu->set_gyr_cov_scale(V3D(gyr_cov, gyr_cov, gyr_cov));
  p_imu->set_acc_cov_scale(V3D(acc_cov, acc_cov, acc_cov));
  p_imu->set_inv_expo_cov(inv_expo_cov);
  p_imu->set_gyr_bias_cov(V3D(0.0001, 0.0001, 0.0001));
  p_imu->set_acc_bias_cov(V3D(0.0001, 0.0001, 0.0001));
  p_imu->set_imu_init_frame_num(imu_int_frame);

  // Initial uncertainty of the accelerometer bias and of gravity. The default
  // is the FAST-LIVO2 value (variance 1e-5). It is tighter than the real error
  // when the rig moves at the start, which can make a run diverge; but 0.1
  // m/s^2 made Newer College Quad-Hard diverge with images on. See
  // docs/stairs_divergence_check.md before changing it.
  _state.cov.block<6, 6>(13, 13) = MD(6, 6)::Identity() * init_acc_sigma * init_acc_sigma;

  if (!imu_en) p_imu->disable_imu();
  if (!gravity_est_en) p_imu->disable_gravity_est();
  if (!ba_bg_est_en) p_imu->disable_bias_est();
  if (!exposure_estimate_en || multi_fisheye_en) p_imu->disable_exposure_est();

  slam_mode_ = (img_en && lidar_en) ? LIVO : imu_en ? ONLY_LIO : ONLY_LO;
}

void LIVMapper::initializeFiles() 
{
  if (pcd_save_en && colmap_output_en)
  {
      const std::string folderPath = std::string(ROOT_DIR) + "/scripts/colmap_output.sh";
      
      std::string chmodCommand = "chmod +x " + folderPath;
      
      int chmodRet = system(chmodCommand.c_str());  
      if (chmodRet != 0) {
          std::cerr << "Failed to set execute permissions for the script." << std::endl;
          return;
      }

      int executionRet = system(folderPath.c_str());
      if (executionRet != 0) {
          std::cerr << "Failed to execute the script." << std::endl;
          return;
      }
  }
  if(colmap_output_en) fout_points.open(std::string(ROOT_DIR) + "Log/Colmap/sparse/0/points3D.txt", std::ios::out);
  if(pcd_save_en) fout_lidar_pos.open(std::string(ROOT_DIR) + "Log/pcd/lidar_poses.txt", std::ios::out);
  if(img_save_en) fout_visual_pos.open(std::string(ROOT_DIR) + "Log/image/image_poses.txt", std::ios::out);
  fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"), std::ios::out);
  fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), std::ios::out);
  if (multi_fisheye_en)
  {
    fout_vio_timing.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + "_timing.csv", std::ios::out);
    fout_vio_timing << "timestamp,mode,cameras,selected_patches,vio_ms,map_points,active_ids,lidar_weak_ratio,accepted_patches,camera_quotas,temporal_selected_patches,guard_accepted_steps,guard_rejected_steps,guard_backtracks,guard_initial_cost,guard_final_cost,guard_status,incremental_pool_size,geometry_rejections,brightness_gains,brightness_biases,brightness_fit_rejections,brightness_bound_fits,selected_incidence_p50,selected_incidence_p90,selected_high_incidence_ratio,appearance_writes,extra_view_ratio,camera_time_offsets_ms,camera_accepted\n";
    if (patch_dump_en)
    {
      fout_patches.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + "_patches.csv", std::ios::out);
      fout_patches << "timestamp,camera,u,v,incidence_deg\n";
    }
  }
}

void LIVMapper::initializeSubscribersAndPublishers(ros::NodeHandle &nh, image_transport::ImageTransport &it) 
{
  sub_pcl = p_pre->lidar_type == AVIA ? 
            nh.subscribe(lid_topic, 200000, &LIVMapper::livox_pcl_cbk, this): 
            nh.subscribe(lid_topic, 200000, &LIVMapper::standard_pcl_cbk, this);
  sub_imu = nh.subscribe(imu_topic, 200000, &LIVMapper::imu_cbk, this);
  if (multi_fisheye_en)
  {
    for (int i = 0; i < camera_count; ++i)
    {
      if (compressed_images)
        camera_subscribers.push_back(nh.subscribe<sensor_msgs::CompressedImage>(
            camera_topics[i], kImageQueueLength,
            [this, i](const sensor_msgs::CompressedImageConstPtr &msg) { compressed_img_cbk(msg, i); }));
      else
        camera_subscribers.push_back(nh.subscribe<sensor_msgs::Image>(
            camera_topics[i], kImageQueueLength,
            [this, i](const sensor_msgs::ImageConstPtr &msg) { img_cbk(msg, i); }));
    }
  }
  else
    sub_img = nh.subscribe<sensor_msgs::Image>(
        img_topic, 200000,
        [this](const sensor_msgs::ImageConstPtr &msg) { img_cbk(msg, 0); });
  
  pubLaserCloudFullRes = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 100);
  pubNormal = nh.advertise<visualization_msgs::MarkerArray>("visualization_marker", 100);
  pubSubVisualMap = nh.advertise<sensor_msgs::PointCloud2>("/cloud_visual_sub_map_before", 100);
  pubLaserCloudEffect = nh.advertise<sensor_msgs::PointCloud2>("/cloud_effected", 100);
  pubLaserCloudMap = nh.advertise<sensor_msgs::PointCloud2>("/Laser_map", 100);
  pubOdomAftMapped = nh.advertise<nav_msgs::Odometry>("/aft_mapped_to_init", 10);
  pubPath = nh.advertise<nav_msgs::Path>("/path", 10);
  plane_pub = nh.advertise<visualization_msgs::Marker>("/planner_normal", 1);
  voxel_pub = nh.advertise<visualization_msgs::MarkerArray>("/voxels", 1);
  pubLaserCloudDyn = nh.advertise<sensor_msgs::PointCloud2>("/dyn_obj", 100);
  pubLaserCloudDynRmed = nh.advertise<sensor_msgs::PointCloud2>("/dyn_obj_removed", 100);
  pubLaserCloudDynDbg = nh.advertise<sensor_msgs::PointCloud2>("/dyn_obj_dbg_hist", 100);
  mavros_pose_publisher = nh.advertise<geometry_msgs::PoseStamped>("/mavros/vision_pose/pose", 10);
  pubImage = it.advertise("/rgb_img", 1);
  pubImuPropOdom = nh.advertise<nav_msgs::Odometry>("/LIVO2/imu_propagate", 10000);
  imu_prop_timer = nh.createTimer(ros::Duration(0.004), &LIVMapper::imu_prop_callback, this);
  voxelmap_manager->voxel_map_pub_= nh.advertise<visualization_msgs::MarkerArray>("/planes", 10000);
}

void LIVMapper::handleFirstFrame() 
{
  if (!is_first_frame)
  {
    _first_lidar_time = LidarMeasures.last_lio_update_time;
    p_imu->first_lidar_time = _first_lidar_time; // Only for IMU data log
    is_first_frame = true;
    cout << "FIRST LIDAR FRAME!" << endl;
  }
}

void LIVMapper::gravityAlignment() 
{
  if (!p_imu->imu_need_init && !gravity_align_finished) 
  {
    std::cout << "Gravity Alignment Starts" << std::endl;
    V3D ez(0, 0, -1), gz(_state.gravity);
    Quaterniond G_q_I0 = Quaterniond::FromTwoVectors(gz, ez);
    M3D G_R_I0 = G_q_I0.toRotationMatrix();

    _state.pos_end = G_R_I0 * _state.pos_end;
    _state.rot_end = G_R_I0 * _state.rot_end;
    _state.vel_end = G_R_I0 * _state.vel_end;
    _state.gravity = G_R_I0 * _state.gravity;
    gravity_align_finished = true;
    std::cout << "Gravity Alignment Finished" << std::endl;
  }
}

void LIVMapper::processImu() 
{
  // double t0 = omp_get_wtime();

  p_imu->Process2(LidarMeasures, _state, feats_undistort);

  if (gravity_align_en) gravityAlignment();

  state_propagat = _state;
  voxelmap_manager->state_ = _state;
  voxelmap_manager->feats_undistort_ = feats_undistort;

  // double t_prop = omp_get_wtime();

  // std::cout << "[ Mapping ] feats_undistort: " << feats_undistort->size() << std::endl;
  // std::cout << "[ Mapping ] predict cov: " << _state.cov.diagonal().transpose() << std::endl;
  // std::cout << "[ Mapping ] predict sta: " << state_propagat.pos_end.transpose() << state_propagat.vel_end.transpose() << std::endl;
}

void LIVMapper::stateEstimationAndMapping() 
{
  switch (LidarMeasures.lio_vio_flg) 
  {
    case VIO:
      handleVIO();
      break;
    case LIO:
    case LO:
      handleLIO();
      break;
  }
}

void LIVMapper::handleVIO() 
{
  euler_cur = RotMtoEuler(_state.rot_end);
  fout_pre << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
            << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
            << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << std::endl;
    
  if (pcl_w_wait_pub->empty() || (pcl_w_wait_pub == nullptr)) 
  {
    std::cout << "[ VIO ] No point!!!" << std::endl;
    return;
  }
    
  std::cout << "[ VIO ] Raw feature num: " << pcl_w_wait_pub->points.size() << std::endl;

  const bool plot_visual = fabs((LidarMeasures.last_lio_update_time - _first_lidar_time) - plot_time) < (frame_cnt / 2 * 0.1);
  const auto &images = LidarMeasures.measures.back().camera_images;
  if (images.size() != camera_vios.size())
  {
    ROS_ERROR("Camera packet size does not match configured camera count");
    return;
  }
  {
    // Unsynchronized cameras: each image was taken at its own time, while the
    // state refers to the group time. Compensate the offset per camera.
    const auto &group = LidarMeasures.measures.back();
    std::ostringstream offsets;
    const bool compensate = multi_fisheye_en && camera_time_compensation_en &&
                            group.camera_times.size() == camera_vios.size();
    const V3D omega_b = p_imu->last_angular_velocity();
    for (size_t i = 0; i < camera_vios.size(); ++i)
    {
      const double dt = compensate ? group.camera_times[i] - group.camera_group_time : 0.0;
      if (compensate) camera_vios[i]->setCaptureTimeOffset(dt, omega_b, _state.vel_end, _state.rot_end);
      if (i) offsets << ';';
      offsets << dt * 1000.0;
    }
    last_camera_time_offsets_ms = compensate ? offsets.str() : std::string("off");
  }
  const double vio_start_time = omp_get_wtime();
  if (spherical_patch_en)
    runSphericalVIO(images);
  else
    for (size_t i = 0; i < camera_vios.size(); ++i)
    {
      camera_vios[i]->plot_flag = plot_visual;
      cv::Mat image = images[i];
      camera_vios[i]->processFrame(image, _pv_list, voxelmap_manager->voxel_map_,
                                   LidarMeasures.last_lio_update_time - _first_lidar_time);
    }
  const double vio_elapsed_ms = (omp_get_wtime() - vio_start_time) * 1000.0;
  if (fout_vio_timing.is_open())
  {
    size_t map_points = 0;
    int selected_patches = last_selected_spherical_patches;
    int active_cameras = last_active_spherical_cameras;
    std::string active_ids = last_active_camera_ids;
    if (spherical_patch_en)
    {
      if (shared_spherical_map_en)
        map_points = camera_vios[0]->spherical_map->voxels.size();
      else
        for (const auto &manager : camera_vios) map_points += manager->spherical_map->voxels.size();
    }
    else
    {
      selected_patches = 0;
      active_cameras = static_cast<int>(camera_vios.size());
      std::ostringstream ids;
      for (size_t i = 0; i < camera_vios.size(); ++i)
      {
        if (i) ids << ';';
        ids << i;
      }
      active_ids = ids.str();
      for (const auto &manager : camera_vios)
      {
        selected_patches += manager->total_points;
        map_points += manager->feat_map.size();
      }
    }
    fout_vio_timing << std::fixed << std::setprecision(6)
                    << LidarMeasures.last_lio_update_time << ','
                    << (spherical_patch_en ? "spherical_joint" : "legacy_sequential") << ','
                    << active_cameras << ',' << selected_patches << ','
                    << vio_elapsed_ms << ',' << map_points << ','
                    << active_ids << ','
                    << last_lidar_weak_ratio << ','
                    << last_accepted_spherical_patches << ',' << last_camera_quotas << ','
                    << last_temporal_selected_spherical_patches << ','
                    << last_visual_guard_accepted_steps << ',' << last_visual_guard_rejected_steps << ','
                    << last_visual_guard_backtracks << ',' << std::setprecision(12) << last_visual_guard_initial_cost << ','
                    << last_visual_guard_final_cost << ',' << last_visual_guard_status << ','
                    << last_incremental_pool_size << ','
                    << last_geometry_rejections << ','
                    << last_spherical_brightness_gains << ',' << last_spherical_brightness_biases << ','
                    << last_brightness_fit_rejections << ',' << last_brightness_bound_fits << ','
                    << last_selected_incidence_p50 << ',' << last_selected_incidence_p90 << ','
                    << last_selected_high_incidence_ratio << ',' << last_appearance_writes << ','
                    << last_extra_view_ratio << ',' << last_camera_time_offsets_ms << ','
                    << last_camera_accepted << '\n';
  }
  // All camera images share a capture time. Reproject using the final fused
  // state, including the updates from cameras processed later in the group.
  for (const auto &manager : camera_vios)
    manager->updateFrameState(_state);

  if (imu_prop_enable) 
  {
    ekf_finish_once = true;
    latest_ekf_state = _state;
    latest_ekf_time = LidarMeasures.last_lio_update_time;
    state_update_flg = true;
  }

  // int size_sub_map = vio_manager->visual_sub_map_cur.size();
  // visual_sub_map->reserve(size_sub_map);
  // for (int i = 0; i < size_sub_map; i++) 
  // {
  //   PointType temp_map;
  //   temp_map.x = vio_manager->visual_sub_map_cur[i]->pos_[0];
  //   temp_map.y = vio_manager->visual_sub_map_cur[i]->pos_[1];
  //   temp_map.z = vio_manager->visual_sub_map_cur[i]->pos_[2];
  //   temp_map.intensity = 0.;
  //   visual_sub_map->push_back(temp_map);
  // }

  publish_frame_world(pubLaserCloudFullRes, vio_manager);
  publish_img_rgb(pubImage, vio_manager);

  euler_cur = RotMtoEuler(_state.rot_end);
  fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
            << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
            << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
}

void LIVMapper::handleLIO() 
{    
  euler_cur = RotMtoEuler(_state.rot_end);
  fout_pre << setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
           << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
           << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << endl;
           
  if (feats_undistort->empty() || (feats_undistort == nullptr)) 
  {
    std::cout << "[ LIO ]: No point!!!" << std::endl;
    return;
  }

  double t0 = omp_get_wtime();

  downSizeFilterSurf.setInputCloud(feats_undistort);
  downSizeFilterSurf.filter(*feats_down_body);
  
  double t_down = omp_get_wtime();

  feats_down_size = feats_down_body->points.size();
  voxelmap_manager->feats_down_body_ = feats_down_body;
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, feats_down_world);
  voxelmap_manager->feats_down_world_ = feats_down_world;
  voxelmap_manager->feats_down_size_ = feats_down_size;
  
  if (!lidar_map_inited) 
  {
    lidar_map_inited = true;
    voxelmap_manager->BuildVoxelMap();
  }

  double t1 = omp_get_wtime();

  voxelmap_manager->StateEstimation(state_propagat);
  _state = voxelmap_manager->state_;
  _pv_list = voxelmap_manager->pv_list_;

  double t2 = omp_get_wtime();

  if (imu_prop_enable) 
  {
    ekf_finish_once = true;
    latest_ekf_state = _state;
    latest_ekf_time = LidarMeasures.last_lio_update_time;
    state_update_flg = true;
  }

  if (pose_output_en) 
  {
    static bool pos_opend = false;
    static int ocount = 0;
    std::ofstream outFile, evoFile;
    if (!pos_opend) 
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::out);
      pos_opend = true;
      if (!evoFile.is_open()) ROS_ERROR("open fail\n");
    } 
    else 
    {
      evoFile.open(std::string(ROOT_DIR) + "Log/result/" + seq_name + ".txt", std::ios::app);
      if (!evoFile.is_open()) ROS_ERROR("open fail\n");
    }
    Eigen::Matrix4d outT;
    Eigen::Quaterniond q(_state.rot_end);
    evoFile << std::fixed;
    evoFile << LidarMeasures.last_lio_update_time << " " << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " "
            << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
  }
  
  euler_cur = RotMtoEuler(_state.rot_end);
  geoQuat = tf::createQuaternionMsgFromRollPitchYaw(euler_cur(0), euler_cur(1), euler_cur(2));
  publish_odometry(pubOdomAftMapped);

  double t3 = omp_get_wtime();

  PointCloudXYZI::Ptr world_lidar(new PointCloudXYZI());
  transformLidar(_state.rot_end, _state.pos_end, feats_down_body, world_lidar);
  for (size_t i = 0; i < world_lidar->points.size(); i++) 
  {
    voxelmap_manager->pv_list_[i].point_w << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;
    M3D point_crossmat = voxelmap_manager->cross_mat_list_[i];
    M3D var = voxelmap_manager->body_cov_list_[i];
    var = (_state.rot_end * extR) * var * (_state.rot_end * extR).transpose() +
          (-point_crossmat) * _state.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() + _state.cov.block<3, 3>(3, 3);
    voxelmap_manager->pv_list_[i].var = var;
  }
  voxelmap_manager->UpdateVoxelMap(voxelmap_manager->pv_list_);
  std::cout << "[ LIO ] Update Voxel Map" << std::endl;
  _pv_list = voxelmap_manager->pv_list_;
  
  double t4 = omp_get_wtime();

  if(voxelmap_manager->config_setting_.map_sliding_en)
  {
    voxelmap_manager->mapSliding();
  }
  
  PointCloudXYZI::Ptr laserCloudFullRes(dense_map_en ? feats_undistort : feats_down_body);
  int size = laserCloudFullRes->points.size();
  PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(size, 1));

  for (int i = 0; i < size; i++) 
  {
    RGBpointBodyToWorld(&laserCloudFullRes->points[i], &laserCloudWorld->points[i]);
  }
  *pcl_w_wait_pub = *laserCloudWorld;

  publish_frame_world(pubLaserCloudFullRes, vio_manager);
  if (pub_effect_point_en) publish_effect_world(pubLaserCloudEffect, voxelmap_manager->ptpl_list_);
  if (voxelmap_manager->config_setting_.is_pub_plane_map_) voxelmap_manager->pubVoxelMap();
  publish_path(pubPath);
  publish_mavros(mavros_pose_publisher);

  frame_num++;
  aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t4 - t0) / frame_num;

  // aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + (t2 - t1) / frame_num;
  // aver_time_map_inre = aver_time_map_inre * (frame_num - 1) / frame_num + (t4 - t3) / frame_num;
  // aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + (solve_time) / frame_num;
  // aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1) / frame_num + solve_const_H_time / frame_num;
  // printf("[ mapping time ]: per scan: propagation %0.6f downsample: %0.6f match: %0.6f solve: %0.6f  ICP: %0.6f  map incre: %0.6f total: %0.6f \n"
  //         "[ mapping time ]: average: icp: %0.6f construct H: %0.6f, total: %0.6f \n",
  //         t_prop - t0, t1 - t_prop, match_time, solve_time, t3 - t1, t5 - t3, t5 - t0, aver_time_icp, aver_time_const_H_time, aver_time_consu);

  // printf("\033[1;36m[ LIO mapping time ]: current scan: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n"
  //         "\033[1;36m[ LIO mapping time ]: average: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n",
  //         t2 - t1, t4 - t3, t4 - t0, aver_time_icp, aver_time_map_inre, aver_time_consu);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m|                         LIO Mapping Time                    |\033[0m\n");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m| %-29s | %-27s |\033[0m\n", "Algorithm Stage", "Time (secs)");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "DownSample", t_down - t0);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "ICP", t2 - t1);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "updateVoxelMap", t4 - t3);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Current Total Time", t4 - t0);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Average Total Time", aver_time_consu);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");

  euler_cur = RotMtoEuler(_state.rot_end);
  fout_out << std::setw(20) << LidarMeasures.last_lio_update_time - _first_lidar_time << " " << euler_cur.transpose() * 57.3 << " "
            << _state.pos_end.transpose() << " " << _state.vel_end.transpose() << " " << _state.bias_g.transpose() << " "
            << _state.bias_a.transpose() << " " << V3D(_state.inv_expo_time, 0, 0).transpose() << " " << feats_undistort->points.size() << std::endl;
}

void LIVMapper::savePCD() 
{
  if (pcd_save_en && (pcl_wait_save->points.size() > 0 || pcl_wait_save_intensity->points.size() > 0) && pcd_save_interval < 0) 
  {
    std::string raw_points_dir = std::string(ROOT_DIR) + "Log/pcd/all_raw_points.pcd";
    std::string downsampled_points_dir = std::string(ROOT_DIR) + "Log/pcd/all_downsampled_points.pcd";
    pcl::PCDWriter pcd_writer;

    if (img_en)
    {
      pcl::PointCloud<pcl::PointXYZRGB>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
      pcl::VoxelGrid<pcl::PointXYZRGB> voxel_filter;
      voxel_filter.setInputCloud(pcl_wait_save);
      voxel_filter.setLeafSize(filter_size_pcd, filter_size_pcd, filter_size_pcd);
      voxel_filter.filter(*downsampled_cloud);
  
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save); // Save the raw point cloud data
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir 
                << " with point count: " << pcl_wait_save->points.size() << RESET << std::endl;
      
      pcd_writer.writeBinary(downsampled_points_dir, *downsampled_cloud); // Save the downsampled point cloud data
      std::cout << GREEN << "Downsampled point cloud data saved to: " << downsampled_points_dir 
                << " with point count after filtering: " << downsampled_cloud->points.size() << RESET << std::endl;

      if(colmap_output_en)
      {
        fout_points << "# 3D point list with one line of data per point\n";
        fout_points << "#  POINT_ID, X, Y, Z, R, G, B, ERROR\n";
        for (size_t i = 0; i < downsampled_cloud->size(); ++i) 
        {
            const auto& point = downsampled_cloud->points[i];
            fout_points << i << " "
                        << std::fixed << std::setprecision(6)
                        << point.x << " " << point.y << " " << point.z << " "
                        << static_cast<int>(point.r) << " "
                        << static_cast<int>(point.g) << " "
                        << static_cast<int>(point.b) << " "
                        << 0 << std::endl;
        }
      }
    }
    else
    {      
      pcd_writer.writeBinary(raw_points_dir, *pcl_wait_save_intensity);
      std::cout << GREEN << "Raw point cloud data saved to: " << raw_points_dir 
                << " with point count: " << pcl_wait_save_intensity->points.size() << RESET << std::endl;
    }
  }
}

void LIVMapper::run() 
{
  ros::Rate rate(5000);
  while (ros::ok()) 
  {
    ros::spinOnce();
    if (!sync_packages(LidarMeasures)) 
    {
      rate.sleep();
      continue;
    }
    handleFirstFrame();

    processImu();

    // if (!p_imu->imu_time_init) continue;

    stateEstimationAndMapping();
  }
  savePCD();
}

void LIVMapper::prop_imu_once(StatesGroup &imu_prop_state, const double dt, V3D acc_avr, V3D angvel_avr)
{
  double mean_acc_norm = p_imu->IMU_mean_acc_norm;
  acc_avr = acc_avr * G_m_s2 / mean_acc_norm - imu_prop_state.bias_a;
  angvel_avr -= imu_prop_state.bias_g;

  M3D Exp_f = Exp(angvel_avr, dt);
  /* propogation of IMU attitude */
  imu_prop_state.rot_end = imu_prop_state.rot_end * Exp_f;

  /* Specific acceleration (global frame) of IMU */
  V3D acc_imu = imu_prop_state.rot_end * acc_avr + V3D(imu_prop_state.gravity[0], imu_prop_state.gravity[1], imu_prop_state.gravity[2]);

  /* propogation of IMU */
  imu_prop_state.pos_end = imu_prop_state.pos_end + imu_prop_state.vel_end * dt + 0.5 * acc_imu * dt * dt;

  /* velocity of IMU */
  imu_prop_state.vel_end = imu_prop_state.vel_end + acc_imu * dt;
}

void LIVMapper::imu_prop_callback(const ros::TimerEvent &e)
{
  if (p_imu->imu_need_init || !new_imu || !ekf_finish_once) { return; }
  mtx_buffer_imu_prop.lock();
  new_imu = false; // 控制propagate频率和IMU频率一致
  if (imu_prop_enable && !prop_imu_buffer.empty())
  {
    static double last_t_from_lidar_end_time = 0;
    if (state_update_flg)
    {
      imu_propagate = latest_ekf_state;
      // drop all useless imu pkg
      while ((!prop_imu_buffer.empty() && prop_imu_buffer.front().header.stamp.toSec() < latest_ekf_time))
      {
        prop_imu_buffer.pop_front();
      }
      last_t_from_lidar_end_time = 0;
      for (int i = 0; i < prop_imu_buffer.size(); i++)
      {
        double t_from_lidar_end_time = prop_imu_buffer[i].header.stamp.toSec() - latest_ekf_time;
        double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
        // cout << "prop dt" << dt << ", " << t_from_lidar_end_time << ", " << last_t_from_lidar_end_time << endl;
        V3D acc_imu(prop_imu_buffer[i].linear_acceleration.x, prop_imu_buffer[i].linear_acceleration.y, prop_imu_buffer[i].linear_acceleration.z);
        V3D omg_imu(prop_imu_buffer[i].angular_velocity.x, prop_imu_buffer[i].angular_velocity.y, prop_imu_buffer[i].angular_velocity.z);
        prop_imu_once(imu_propagate, dt, acc_imu, omg_imu);
        last_t_from_lidar_end_time = t_from_lidar_end_time;
      }
      state_update_flg = false;
    }
    else
    {
      V3D acc_imu(newest_imu.linear_acceleration.x, newest_imu.linear_acceleration.y, newest_imu.linear_acceleration.z);
      V3D omg_imu(newest_imu.angular_velocity.x, newest_imu.angular_velocity.y, newest_imu.angular_velocity.z);
      double t_from_lidar_end_time = newest_imu.header.stamp.toSec() - latest_ekf_time;
      double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
      prop_imu_once(imu_propagate, dt, acc_imu, omg_imu);
      last_t_from_lidar_end_time = t_from_lidar_end_time;
    }

    V3D posi, vel_i;
    Eigen::Quaterniond q;
    posi = imu_propagate.pos_end;
    vel_i = imu_propagate.vel_end;
    q = Eigen::Quaterniond(imu_propagate.rot_end);
    imu_prop_odom.header.frame_id = "world";
    imu_prop_odom.header.stamp = newest_imu.header.stamp;
    imu_prop_odom.pose.pose.position.x = posi.x();
    imu_prop_odom.pose.pose.position.y = posi.y();
    imu_prop_odom.pose.pose.position.z = posi.z();
    imu_prop_odom.pose.pose.orientation.w = q.w();
    imu_prop_odom.pose.pose.orientation.x = q.x();
    imu_prop_odom.pose.pose.orientation.y = q.y();
    imu_prop_odom.pose.pose.orientation.z = q.z();
    imu_prop_odom.twist.twist.linear.x = vel_i.x();
    imu_prop_odom.twist.twist.linear.y = vel_i.y();
    imu_prop_odom.twist.twist.linear.z = vel_i.z();
    pubImuPropOdom.publish(imu_prop_odom);
  }
  mtx_buffer_imu_prop.unlock();
}

void LIVMapper::transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud, PointCloudXYZI::Ptr &trans_cloud)
{
  PointCloudXYZI().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());
  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (extR * p + extT) + t);
    PointType pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

void LIVMapper::pointBodyToWorld(const PointType &pi, PointType &po)
{
  V3D p_body(pi.x, pi.y, pi.z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po.x = p_global(0);
  po.y = p_global(1);
  po.z = p_global(2);
  po.intensity = pi.intensity;
}

template <typename T> void LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
  V3D p_body(pi[0], pi[1], pi[2]);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po[0] = p_global(0);
  po[1] = p_global(1);
  po[2] = p_global(2);
}

template <typename T> Matrix<T, 3, 1> LIVMapper::pointBodyToWorld(const Matrix<T, 3, 1> &pi)
{
  V3D p(pi[0], pi[1], pi[2]);
  p = (_state.rot_end * (extR * p + extT) + _state.pos_end);
  Matrix<T, 3, 1> po(p[0], p[1], p[2]);
  return po;
}

void LIVMapper::RGBpointBodyToWorld(PointType const *const pi, PointType *const po)
{
  V3D p_body(pi->x, pi->y, pi->z);
  V3D p_global(_state.rot_end * (extR * p_body + extT) + _state.pos_end);
  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = pi->intensity;
}

void LIVMapper::RGBpointBodyLidarToIMU(PointType const *const pi, PointType *const po)
{
  V3D p_body_lidar(pi->x, pi->y, pi->z);
  V3D p_body_imu(extR * p_body_lidar + extT);

  po->x = p_body_imu(0);
  po->y = p_body_imu(1);
  po->z = p_body_imu(2);
  po->intensity = pi->intensity;
}

// Caller holds mtx_buffer.
void LIVMapper::openStartGate(double scan_start, const PointCloudXYZI &scan)
{
  if (scan.empty() || !start_gate.onScan(scan_start, scan_start + scan.points.back().curvature / 1000.0)) return;
  start_gate.dropEarlyImu(imu_buffer, [](const sensor_msgs::Imu::ConstPtr &imu) { return imu->header.stamp.toSec(); });
  printf("[ Start ] first scan %.6f to %.6f, %zu IMU messages held\n",
         start_gate.scanStart(), start_gate.scanEnd(), imu_buffer.size());
}

void LIVMapper::standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg)
{
  if (!lidar_en) return;
  mtx_buffer.lock();

  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  p_pre->process(msg, ptr);
  // Scan start time. last_time_shift_ms is non-zero only when the driver
  // stamps the scan end and gives negative point offsets (see Preprocess).
  double cur_head_time = msg->header.stamp.toSec() + lidar_time_offset;
  if (p_pre->last_time_shift_ms != 0.0) cur_head_time += p_pre->last_time_shift_ms / 1000.0;
  // cout<<"got feature"<<endl;
  if (cur_head_time < last_timestamp_lidar)
  {
    ROS_ERROR("lidar loop back, clear buffer");
    lid_raw_data_buffer.clear();
  }
  lid_raw_data_buffer.push_back(ptr);
  lid_header_time_buffer.push_back(cur_head_time);
  last_timestamp_lidar = cur_head_time;
  openStartGate(cur_head_time, *ptr);

  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void LIVMapper::livox_pcl_cbk(const livox_ros_driver::CustomMsg::ConstPtr &msg_in)
{
  if (!lidar_en) return;
  mtx_buffer.lock();
  livox_ros_driver::CustomMsg::Ptr msg(new livox_ros_driver::CustomMsg(*msg_in));
  // if ((abs(msg->header.stamp.toSec() - last_timestamp_lidar) > 0.2 && last_timestamp_lidar > 0) || sync_jump_flag)
  // {
  //   ROS_WARN("lidar jumps %.3f\n", msg->header.stamp.toSec() - last_timestamp_lidar);
  //   sync_jump_flag = true;
  //   msg->header.stamp = ros::Time().fromSec(last_timestamp_lidar + 0.1);
  // }
  if (abs(last_timestamp_imu - msg->header.stamp.toSec()) > 1.0 && !imu_buffer.empty())
  {
    double timediff_imu_wrt_lidar = last_timestamp_imu - msg->header.stamp.toSec();
    printf("\033[95mSelf sync IMU and LiDAR, HARD time lag is %.10lf \n\033[0m", timediff_imu_wrt_lidar - 0.100);
    // imu_time_offset = timediff_imu_wrt_lidar;
  }

  double cur_head_time = msg->header.stamp.toSec();
  ROS_INFO("Get LiDAR, its header time: %.6f", cur_head_time);
  if (cur_head_time < last_timestamp_lidar)
  {
    ROS_ERROR("lidar loop back, clear buffer");
    lid_raw_data_buffer.clear();
  }
  // ROS_INFO("get point cloud at time: %.6f", msg->header.stamp.toSec());
  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  p_pre->process(msg, ptr);

  if (!ptr || ptr->empty()) {
    ROS_ERROR("Received an empty point cloud");
    mtx_buffer.unlock();
    return;
  }

  lid_raw_data_buffer.push_back(ptr);
  lid_header_time_buffer.push_back(cur_head_time);
  last_timestamp_lidar = cur_head_time;
  openStartGate(cur_head_time, *ptr);

  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void LIVMapper::imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in)
{
  if (!imu_en) return;

  // The driver fix below needs a LiDAR stamp. Otherwise early messages are held.
  if (last_timestamp_lidar < 0.0 && ros_driver_fix_en) return;
  // ROS_INFO("get imu at time: %.6f", msg_in->header.stamp.toSec());
  sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));
  msg->header.stamp = ros::Time().fromSec(msg->header.stamp.toSec() - imu_time_offset);
  double timestamp = msg->header.stamp.toSec();

  if (last_timestamp_lidar >= 0.0 && fabs(last_timestamp_lidar - timestamp) > 0.5 && (!ros_driver_fix_en))
  {
    ROS_WARN("IMU and LiDAR not synced! delta time: %lf .\n", last_timestamp_lidar - timestamp);
  }

  if (ros_driver_fix_en) timestamp += std::round(last_timestamp_lidar - timestamp);
  msg->header.stamp = ros::Time().fromSec(timestamp);

  mtx_buffer.lock();

  if (last_timestamp_imu > 0.0 && timestamp < last_timestamp_imu)
  {
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    ROS_ERROR("imu loop back, offset: %lf \n", last_timestamp_imu - timestamp);
    return;
  }

  // if (last_timestamp_imu > 0.0 && timestamp > last_timestamp_imu + 0.2)
  // {

  //   ROS_WARN("imu time stamp Jumps %0.4lf seconds \n", timestamp - last_timestamp_imu);
  //   mtx_buffer.unlock();
  //   sig_buffer.notify_all();
  //   return;
  // }

  if (!start_gate.acceptImu(timestamp))
  {
    mtx_buffer.unlock();
    return;
  }

  last_timestamp_imu = timestamp;

  imu_buffer.push_back(msg);
  start_gate.limitHeldImu(imu_buffer, [](const sensor_msgs::Imu::ConstPtr &imu) { return imu->header.stamp.toSec(); });
  // cout<<"got imu: "<<timestamp<<" imu size "<<imu_buffer.size()<<endl;
  mtx_buffer.unlock();
  if (imu_prop_enable)
  {
    mtx_buffer_imu_prop.lock();
    if (imu_prop_enable && !p_imu->imu_need_init) { prop_imu_buffer.push_back(*msg); }
    newest_imu = *msg;
    new_imu = true;
    mtx_buffer_imu_prop.unlock();
  }
  sig_buffer.notify_all();
}

cv::Mat LIVMapper::getImageFromMsg(const sensor_msgs::ImageConstPtr &img_msg)
{
  cv::Mat img;
  img = cv_bridge::toCvCopy(img_msg, "bgr8")->image;
  return img;
}

void LIVMapper::img_cbk(const sensor_msgs::ImageConstPtr &msg_in, size_t camera_id)
{
  if (!img_en) return;
  if (camera_id >= static_cast<size_t>(camera_count)) return;
  // if ((abs(msg->header.stamp.toSec() - last_timestamp_img) > 0.2 && last_timestamp_img > 0) || sync_jump_flag)
  // {
  //   ROS_WARN("img jumps %.3f\n", msg->header.stamp.toSec() - last_timestamp_img);
  //   sync_jump_flag = true;
  //   msg->header.stamp = ros::Time().fromSec(last_timestamp_img + 0.1);
  // }

  // Hiliti2022 40Hz
  if (hilti_en)
  {
    if (!multi_fisheye_en)
    {
      static int frame_counter = 0;
      if (++frame_counter % 4 != 0) return;
    }
  }
  // double msg_header_time =  msg->header.stamp.toSec();
  double msg_header_time = msg_in->header.stamp.toSec() + img_time_offset;
  if (multi_fisheye_en)
  {
    try { enqueueMultiFisheyeImage(getImageFromMsg(msg_in), msg_header_time, camera_id); }
    catch (const std::exception &error)
    {
      ROS_WARN_THROTTLE(5.0, "Failed to decode raw fisheye image: %s", error.what());
    }
    return;
  }
  if (abs(msg_header_time - last_timestamp_img) < 0.001) return;
  ROS_INFO("Get image, its header time: %.6f", msg_header_time);
  if (last_timestamp_lidar < 0) return;

  if (msg_header_time < last_timestamp_img)
  {
    ROS_ERROR("image loop back. \n");
    return;
  }

  mtx_buffer.lock();

  double img_time_correct = msg_header_time; // last_timestamp_lidar + 0.105;

  if (img_time_correct - last_timestamp_img < 0.02)
  {
    ROS_WARN("Image need Jumps: %.6f", img_time_correct);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    return;
  }

  cv::Mat img_cur = getImageFromMsg(msg_in);
  img_buffer.push_back(img_cur);
  img_group_buffer.push_back({img_cur});
  img_group_time_buffer.push_back({img_time_correct});
  img_time_buffer.push_back(img_time_correct);

  last_timestamp_img = img_time_correct;
  mtx_buffer.unlock();
  sig_buffer.notify_all();
}

void LIVMapper::runSphericalVIO(const std::vector<cv::Mat> &images)
{
  last_selected_spherical_patches = 0;
  last_accepted_spherical_patches = 0;
  last_active_spherical_cameras = 0;
  last_active_camera_ids.clear();
  last_camera_quotas.clear();
  last_camera_accepted.clear();
  last_temporal_selected_spherical_patches = 0;
  last_lidar_weak_ratio = -1.0;
  last_visual_guard_accepted_steps = 0;
  last_visual_guard_rejected_steps = 0;
  last_visual_guard_backtracks = 0;
  last_visual_guard_initial_cost = -1.0;
  last_visual_guard_final_cost = -1.0;
  last_visual_guard_status = "prior_kept";
  last_incremental_pool_size = 0;
  last_geometry_rejections = 0;
  last_brightness_fit_rejections = 0;
  last_brightness_bound_fits = 0;
  last_selected_incidence_p50 = last_selected_incidence_p90 = last_selected_high_incidence_ratio = -1.0;
  last_appearance_writes = 0;
  last_extra_view_ratio = -1.0;
  // Diagnostic only: weakest over strongest eigenvalue of the LiDAR
  // translational information. Selection uses the full posterior instead.
  const M3D lidar_info = 0.5 * (voxelmap_manager->last_lidar_translation_information_ +
                                voxelmap_manager->last_lidar_translation_information_.transpose());
  Eigen::SelfAdjointEigenSolver<M3D> lidar_eigensystem(lidar_info);
  if (lidar_eigensystem.info() == Eigen::Success &&
      lidar_eigensystem.eigenvalues().allFinite() &&
      lidar_eigensystem.eigenvalues()[2] > 1e-8)
    last_lidar_weak_ratio = lidar_eigensystem.eigenvalues()[0] / lidar_eigensystem.eigenvalues()[2];

  // The previous rig selection is re-probed first in every camera.
  std::vector<std::shared_ptr<SphericalPatchPoint>> temporal_seeds;
  std::unordered_set<const SphericalPatchPoint *> temporal_seed_ids;
  for (const auto &manager : camera_vios)
    for (const auto &observation : manager->spherical_selected)
      if (temporal_seed_ids.insert(observation.point.get()).second)
        temporal_seeds.push_back(observation.point);
  // Pose posterior after the LiDAR update, as L*L^T = P_pose/photometric_variance.
  MD(6, 6) posterior_factor = MD(6, 6)::Zero();
  bool posterior_factor_valid = false;
  {
    const MD(6, 6) covariance = _state.cov.block<6, 6>(0, 0);
    Eigen::LLT<MD(6, 6)> factor(0.5 * (covariance + covariance.transpose()).eval() / IMG_POINT_COV);
    if (factor.info() == Eigen::Success)
    {
      posterior_factor = factor.matrixL();
      posterior_factor_valid = posterior_factor.allFinite();
    }
  }
  for (const auto &manager : camera_vios)
    manager->spherical_plane_associations = &voxelmap_manager->ptpl_list_;
  const size_t budget = static_cast<size_t>(total_patch_budget);
  for (size_t i = 0; i < camera_vios.size(); ++i)
    camera_vios[i]->prepareSphericalFrame(images[i], _pv_list, information_selection_en,
                                           posterior_factor_valid ? &posterior_factor : nullptr,
                                           temporal_seeds, budget);

  // Select at most `budget` observations from all cameras, at most one per
  // shared world patch and from at most `max_active_cameras` cameras.
  std::vector<int> camera_quotas(camera_vios.size(), 0);
  if (information_selection_en && posterior_factor_valid)
  {
    // Greedy log-det selection over a bounded shortlist: three candidates
    // per budgeted patch, split evenly across cameras.
    const size_t pool_limit = 3 * budget;
    const size_t per_camera = std::max<size_t>(1, pool_limit / camera_vios.size());
    std::vector<SphericalInformationCandidate> pool;
    std::vector<std::pair<size_t, size_t>> observation_ids;
    for (size_t index = 0; index < camera_vios.size(); ++index)
    {
      const auto &candidates = camera_vios[index]->spherical_candidates;
      for (size_t j = 0; j < std::min(per_camera, candidates.size()) && pool.size() < pool_limit; ++j)
      {
        pool.push_back({candidates[j].posterior_information, index,
                       reinterpret_cast<std::uintptr_t>(candidates[j].point.get()),
                       candidates[j].brightness_coupling, candidates[j].brightness_information});
        observation_ids.emplace_back(index, j);
      }
    }
    last_incremental_pool_size = static_cast<int>(pool.size());
    for (size_t id : selectSphericalInformation(pool, budget, max_active_cameras))
    {
      const auto &location = observation_ids[id];
      camera_vios[location.first]->spherical_selected.push_back(
          camera_vios[location.first]->spherical_candidates[location.second]);
      ++camera_quotas[location.first];
    }
  }
  else
  {
    // Ablation baseline (and fallback): rank candidates by image texture.
    std::vector<std::pair<size_t, size_t>> ranked;
    for (size_t index = 0; index < camera_vios.size(); ++index)
      for (size_t j = 0; j < camera_vios[index]->spherical_candidates.size(); ++j)
        ranked.emplace_back(index, j);
    std::stable_sort(ranked.begin(), ranked.end(),
                     [this](const std::pair<size_t, size_t> &a, const std::pair<size_t, size_t> &b)
                     {
                       return camera_vios[a.first]->spherical_candidates[a.second].score >
                              camera_vios[b.first]->spherical_candidates[b.second].score;
                     });
    std::unordered_set<const SphericalPatchPoint *> used;
    size_t selected = 0, active_count = 0;
    for (const auto &location : ranked)
    {
      if (selected >= budget) break;
      const auto &candidate = camera_vios[location.first]->spherical_candidates[location.second];
      const bool new_camera = camera_quotas[location.first] == 0;
      if (new_camera && active_count >= static_cast<size_t>(max_active_cameras)) continue;
      if (!used.insert(candidate.point.get()).second) continue;
      camera_vios[location.first]->spherical_selected.push_back(candidate);
      ++camera_quotas[location.first];
      ++selected;
      if (new_camera) ++active_count;
    }
  }
  std::vector<size_t> active;
  std::ostringstream quota_log, active_ids;
  for (size_t i = 0; i < camera_quotas.size(); ++i)
  {
    if (i) quota_log << ';';
    quota_log << camera_quotas[i];
    if (!camera_quotas[i]) continue;
    if (!active.empty()) active_ids << ';';
    active_ids << i;
    active.push_back(i);
  }
  last_camera_quotas = quota_log.str();
  last_active_camera_ids = active_ids.str();
  last_active_spherical_cameras = static_cast<int>(active.size());
  for (size_t index : active)
  {
    last_selected_spherical_patches += static_cast<int>(camera_vios[index]->spherical_selected.size());
    for (const auto &observation : camera_vios[index]->spherical_selected)
      if (temporal_seed_ids.count(observation.point.get())) ++last_temporal_selected_spherical_patches;
  }
  {
    // Logging only: how far from the optical axis the selected patches lie.
    std::vector<double> incidence;
    for (size_t index : active)
      for (const auto &observation : camera_vios[index]->spherical_selected)
      {
        const V3D pc = camera_vios[index]->new_frame_->w2f(observation.point->center_w);
        incidence.push_back(std::atan2(std::hypot(pc.x(), pc.y()), pc.z()) * 180.0 / M_PI);
        if (patch_dump_en && fout_patches.is_open())
        {
          const V2D px = camera_vios[index]->cam->world2cam(pc);
          fout_patches << std::fixed << std::setprecision(6) << LidarMeasures.last_lio_update_time << ',' << index << ','
                       << std::setprecision(2) << px.x() << ',' << px.y() << ',' << incidence.back() << '\n';
        }
      }
    if (!incidence.empty())
    {
      std::sort(incidence.begin(), incidence.end());
      last_selected_incidence_p50 = incidence[incidence.size() / 2];
      last_selected_incidence_p90 = incidence[std::min(incidence.size() - 1, incidence.size() * 9 / 10)];
      last_selected_high_incidence_ratio =
          static_cast<double>(incidence.end() - std::upper_bound(incidence.begin(), incidence.end(), 60.0)) /
          incidence.size();
    }
    // Share of selected observations matched against an extra appearance.
    size_t extra = 0;
    for (size_t index : active)
      for (const auto &observation : camera_vios[index]->spherical_selected)
        if (observation.view >= 0) ++extra;
    if (!incidence.empty()) last_extra_view_ratio = static_cast<double>(extra) / incidence.size();
  }

  // One joint, guarded and transactional visual update for all selected
  // cameras: a step is kept only if it decreases the fixed-support cost, and
  // the whole update (mean and covariance) is rejected if the final cost or
  // support check fails.
  auto update_from_cameras = [this](const std::vector<size_t> &indices)
  {
    if (indices.empty()) return;
    const StatesGroup prior_state = _state;
    const MD(DIM_STATE, DIM_STATE) prior_information = prior_state.cov.inverse();
    // visual_pose_only: Schmidt update. The visual step uses the marginal
    // pose information of the prior and changes only the pose; velocity,
    // IMU biases and gravity keep their estimates and covariance.
    MD(6, 6) prior_pose_information = MD(6, 6)::Zero();
    if (visual_pose_only_en &&
        !sphere::marginalPoseInformation<DIM_STATE>(prior_state.cov, prior_pose_information))
    { last_visual_guard_status = "pose_prior_rejected"; return; }
    MD(6, 6) visual_information = MD(6, 6)::Zero();
    MD(6, 1) visual_gradient = MD(6, 1)::Zero();
    int accepted_patches = 0;
    bool have_visual_update = false;
    std::vector<std::vector<SphericalCostPatch>> transaction_support(indices.size());
    auto fixed_cost = [&](StatesGroup pose, std::vector<std::vector<SphericalCostPatch>> &support,
                          double &objective, bool fitted_brightness = false, bool record_reference = false)
    {
      const MD(DIM_STATE, 1) delta = pose - prior_state;
      if (visual_pose_only_en)
      {
        const MD(6, 1) pose_delta = delta.block<6, 1>(0, 0);
        objective = pose_delta.dot(prior_pose_information * pose_delta);
      }
      else objective = delta.dot(prior_information * delta);
      double visual_cost = 0.0;
      for (size_t j = 0; j < indices.size(); ++j)
        if (!camera_vios[indices[j]]->evaluateSphericalCost(pose, support[j], visual_cost, fitted_brightness,
                                                                record_reference)) return false;
      objective += visual_cost / IMG_POINT_COV;
      return std::isfinite(objective);
    };
    {
      // Freeze a support set at the LIO prior. Final acceptance on this
      // original set prevents gradual support loss across iterations.
      MD(6, 6) unused_information = MD(6, 6)::Zero();
      MD(6, 1) unused_gradient = MD(6, 1)::Zero();
      double unused_cost = 0.0;
      int support_count = 0;
      for (size_t j = 0; j < indices.size(); ++j)
        camera_vios[indices[j]]->linearizeSpherical(unused_information, unused_gradient, unused_cost,
                                                    support_count, &transaction_support[j]);
      if (spherical_brightness_en)
        for (size_t j = 0; j < indices.size(); ++j)
          for (auto &sample : transaction_support[j])
          {
            sample.gain = camera_vios[indices[j]]->spherical_brightness_prior_gain;
            sample.bias = camera_vios[indices[j]]->spherical_brightness_prior_bias;
          }
      if (support_count < sphere::kMinSupportPatches ||
          !fixed_cost(prior_state, transaction_support, last_visual_guard_initial_cost, false, true))
      { last_visual_guard_status = "initial_support_rejected"; return; }
    }
    for (int iteration = 0; iteration < max_iterations; ++iteration)
    {
      visual_information.setZero();
      visual_gradient.setZero();
      double cost = 0.0;
      accepted_patches = 0;
      std::vector<std::vector<SphericalCostPatch>> iteration_support(indices.size());
      for (size_t j = 0; j < indices.size(); ++j)
        camera_vios[indices[j]]->linearizeSpherical(visual_information, visual_gradient,
                                                    cost, accepted_patches, &iteration_support[j]);
      last_accepted_spherical_patches = accepted_patches;
      if (accepted_patches < sphere::kMinSupportPatches)
      {
        if (have_visual_update)
        {
          // A partially applied mean with the old covariance is not a valid
          // posterior. Reject the complete visual transaction, not just its
          // final iteration, when the linearization loses support.
          _state = prior_state;
          last_visual_guard_status = "support_rejected";
          ROS_WARN_THROTTLE(5.0, "Spherical visual transaction rejected: insufficient support");
        }
        return;
      }
      const MD(DIM_STATE, 1) prior_delta = _state - prior_state;
      MD(DIM_STATE, 1) rhs, increment;
      if (visual_pose_only_en)
      {
        const MD(6, 6) pose_system = prior_pose_information + visual_information / IMG_POINT_COV;
        const MD(6, 1) pose_rhs = prior_pose_information * prior_delta.block<6, 1>(0, 0) +
                                  visual_gradient / IMG_POINT_COV;
        rhs.setZero();
        rhs.block<6, 1>(0, 0) = pose_rhs;
        increment.setZero();
        increment.block<6, 1>(0, 0) = -pose_system.ldlt().solve(pose_rhs);
      }
      else
      {
        MD(DIM_STATE, DIM_STATE) system = prior_information;
        system.block<6, 6>(0, 0) += visual_information / IMG_POINT_COV;
        rhs = prior_information * prior_delta;
        rhs.block<6, 1>(0, 0) += visual_gradient / IMG_POINT_COV;
        increment = -system.ldlt().solve(rhs);
      }
      if (!increment.allFinite())
      {
        _state = prior_state;
        return;
      }
      const double angle = increment.block<3, 1>(0, 0).norm();
      const double translation = increment.block<3, 1>(3, 0).norm();
      const double damping = std::min(1.0, std::min(sphere::kMaxStepRotation / std::max(angle, 1e-12),
                                                   sphere::kMaxStepTranslation / std::max(translation, 1e-12)));
      increment *= damping;
      double accepted_step = 1.0;
      {
        const StatesGroup before_state = _state;
        double before_cost = 0.0;
        const double predicted_half_decrease = -rhs.dot(increment);
        bool accepted = false;
        if (fixed_cost(before_state, iteration_support, before_cost, false, true))
        for (int trial_index = 0; trial_index < sphere::kMaxBacktracks; ++trial_index)
        {
          accepted_step = std::ldexp(1.0, -trial_index);
          StatesGroup trial_state = before_state;
          const MD(DIM_STATE, 1) trial_increment = accepted_step * increment;
          trial_state += trial_increment;
          double trial_cost = 0.0;
          if (fixed_cost(trial_state, iteration_support, trial_cost) &&
              acceptSphericalDescent(before_cost, trial_cost, predicted_half_decrease, accepted_step))
          {
            _state = trial_state;
            accepted = true;
            ++last_visual_guard_accepted_steps;
            break;
          }
          ++last_visual_guard_backtracks;
        }
        if (!accepted)
        {
          _state = before_state;
          ++last_visual_guard_rejected_steps;
          // Keep preceding accepted increments only if the final transaction
          // check also passes; no covariance is committed for a failed step.
          break;
        }
      }
      have_visual_update = true;
      if (angle * damping * accepted_step < 1e-4 && translation * damping * accepted_step < 1e-4) break;
    }
    if (!have_visual_update)
    {
      if (spherical_brightness_en && fixed_cost(_state,transaction_support,last_visual_guard_final_cost,true) &&
          last_visual_guard_final_cost < last_visual_guard_initial_cost)
      {
        for (size_t index : indices) camera_vios[index]->commitSphericalBrightness();
        last_visual_guard_status = "photo_only_committed";
      }
      return;
    }
    // Form the reported covariance at the committed pose, rather than at
    // the previous iterate. Use the same prior once, not once per step.
    MD(6, 6) posterior_visual_information = MD(6, 6)::Zero();
    visual_gradient.setZero();
    double final_cost = 0;
    accepted_patches = 0;
    std::vector<int> camera_accepted(camera_vios.size(), 0);
    for (size_t index : indices)
    {
      const int before = accepted_patches;
      camera_vios[index]->linearizeSpherical(posterior_visual_information, visual_gradient,
                                             final_cost, accepted_patches);
      camera_accepted[index] = accepted_patches - before;
    }
    last_accepted_spherical_patches = accepted_patches;
    {
      std::ostringstream accepted_log;
      for (size_t i = 0; i < camera_accepted.size(); ++i)
        accepted_log << (i ? ";" : "") << camera_accepted[i];
      last_camera_accepted = accepted_log.str();
    }
    if (accepted_patches < sphere::kMinSupportPatches || !posterior_visual_information.allFinite())
    {
      _state = prior_state;
      last_visual_guard_status = "final_support_rejected";
      return;
    }
    MD(DIM_STATE, DIM_STATE) system = prior_information;
    system.block<6, 6>(0, 0) += posterior_visual_information / IMG_POINT_COV;
    if (!fixed_cost(_state,transaction_support,last_visual_guard_final_cost,spherical_brightness_en) ||
        last_visual_guard_final_cost >= last_visual_guard_initial_cost)
    {
      _state = prior_state;
      last_visual_guard_status = "final_cost_rejected";
      return;
    }
    if (visual_pose_only_en)
    {
      MD(DIM_STATE, DIM_STATE) covariance;
      if (!sphere::schmidtPoseCovariance<DIM_STATE>(prior_state.cov, posterior_visual_information / IMG_POINT_COV,
                                                    covariance))
      { _state = prior_state; return; }
      _state.cov = covariance;
    }
    else
    {
      Eigen::LLT<MD(DIM_STATE, DIM_STATE)> factor(0.5 * (system + system.transpose()).eval());
      if (factor.info() != Eigen::Success)
      { _state = prior_state; return; }
      const MD(DIM_STATE, DIM_STATE) covariance = factor.solve(MD(DIM_STATE, DIM_STATE)::Identity());
      if (!covariance.allFinite()) { _state = prior_state; return; }
      _state.cov = 0.5 * (covariance + covariance.transpose()).eval();
    }
    last_visual_guard_status = "committed";
    if (spherical_brightness_en)
      for (size_t index : indices) camera_vios[index]->commitSphericalBrightness();
    if (multi_view_appearance_en)
      for (size_t index : indices)
        last_appearance_writes += camera_vios[index]->updateSphericalAppearances();
    ROS_INFO_THROTTLE(5.0, "Spherical fusion: %d patches, %zu camera(s), budget %d",
                      accepted_patches, indices.size(), total_patch_budget);
  };
  update_from_cameras(active);
  if (spherical_brightness_en && exposure_scale_en)
  {
    std::vector<double> gains;
    for (const auto &manager : camera_vios) gains.push_back(manager->spherical_brightness_gain);
    relaxCommonGain(gains);
    for (size_t i = 0; i < gains.size(); ++i) camera_vios[i]->spherical_brightness_gain = gains[i];
  }

  // All cameras contribute to the common visual map, including cameras not
  // selected for this update. The insertion cap prevents map-growth spikes.
  const int insert_budget = std::max(1, total_patch_budget / 4);
  for (const auto &manager : camera_vios)
  {
    manager->insertSphericalMapPoints(_pv_list, insert_budget);
    last_geometry_rejections += manager->spherical_geometry_rejections;
    last_brightness_fit_rejections += manager->spherical_brightness_fit_rejections;
    last_brightness_bound_fits += manager->spherical_brightness_bound_fits;
  }
  std::ostringstream gains,biases;
  for (size_t i = 0; i < camera_vios.size(); ++i)
  {
    if (i) { gains << ';'; biases << ';'; }
    gains << camera_vios[i]->spherical_brightness_gain;
    biases << camera_vios[i]->spherical_brightness_bias;
  }
  last_spherical_brightness_gains = gains.str();
  last_spherical_brightness_biases = biases.str();
}

void LIVMapper::compressed_img_cbk(const sensor_msgs::CompressedImageConstPtr &msg, size_t camera_id)
{
  if (!img_en || !multi_fisheye_en || camera_id >= static_cast<size_t>(camera_count)) return;
  if (msg->data.empty()) return;
  try
  {
    const cv::Mat encoded(1, static_cast<int>(msg->data.size()), CV_8UC1,
                          const_cast<uint8_t *>(msg->data.data()));
    const cv::Mat image = cv::imdecode(encoded, cv::IMREAD_COLOR);
    if (image.empty())
    {
      ROS_WARN_THROTTLE(5.0, "Empty decoded fisheye image on camera %zu", camera_id);
      return;
    }
    enqueueMultiFisheyeImage(image, msg->header.stamp.toSec() + img_time_offset, camera_id);
  }
  catch (const cv::Exception &error)
  {
    ROS_WARN_THROTTLE(5.0, "Failed to decode compressed fisheye image: %s", error.what());
  }
}

void LIVMapper::enqueueMultiFisheyeImage(const cv::Mat &image, double timestamp, size_t camera_id)
{
    std::lock_guard<std::mutex> lock(mtx_buffer);
    // Frames of one camera closer than the rig synchronization tolerance are duplicates.
    if (timestamp <= last_camera_timestamps[camera_id] + camera_sync_tolerance) return;
    last_camera_timestamps[camera_id] = timestamp;
    auto &queue = camera_frame_buffers[camera_id];
    queue.push_back({timestamp, image});
    if (queue.size() > kImageQueueLength)
    {
      queue.pop_front();
      if (start_gate.open())
        ROS_WARN_THROTTLE(5.0, "Multi-fisheye image queue overflow; check camera synchronization");
    }
    // Images are held until the first scan is known (see start_gate.h).
    if (!start_gate.open()) return;
    while (true)
    {
      bool complete = true;
      for (const auto &buffer : camera_frame_buffers)
        complete = complete && !buffer.empty();
      if (!complete) break;

      double earliest = camera_frame_buffers[0].front().timestamp;
      double latest = earliest;
      size_t earliest_camera = 0;
      for (size_t i = 1; i < camera_frame_buffers.size(); ++i)
      {
        const double t = camera_frame_buffers[i].front().timestamp;
        if (t < earliest) { earliest = t; earliest_camera = i; }
        latest = std::max(latest, t);
      }
      if (latest - earliest > camera_sync_tolerance)
      {
        camera_frame_buffers[earliest_camera].pop_front();
        ROS_WARN_THROTTLE(5.0, "Dropping unsynchronized multi-fisheye image");
        continue;
      }

      std::vector<cv::Mat> group;
      std::vector<double> group_times;
      group.reserve(camera_count);
      group_times.reserve(camera_count);
      double group_time = 0.0;
      for (auto &buffer : camera_frame_buffers)
      {
        group_time += buffer.front().timestamp;
        group_times.push_back(buffer.front().timestamp);
        group.push_back(buffer.front().image);
        buffer.pop_front();
      }
      group_time /= camera_count;
      // Not counted by frame_stride, so the phases do not depend on arrival order.
      if (!start_gate.acceptImage(group_time)) continue;
      // Downsample complete rig groups, not independent camera streams.
      {
        const int stride = hilti_en ? 4 : camera_frame_stride;
        // frame_phase selects which group of each stride is kept; 0 is the
        // original choice. Distinct phases give disjoint image subsets.
        if ((++camera_group_counter + camera_frame_phase % stride) % stride != 0) continue;
      }
      if (group_time <= last_timestamp_img + camera_sync_tolerance) continue;
      img_buffer.push_back(group.front());
      img_group_buffer.push_back(std::move(group));
      img_group_time_buffer.push_back(std::move(group_times));
      img_time_buffer.push_back(group_time);
      last_timestamp_img = group_time;
      if (img_group_buffer.size() > kImageQueueLength)
      {
        img_buffer.pop_front();
        img_group_buffer.pop_front();
        img_group_time_buffer.pop_front();
        img_time_buffer.pop_front();
        ROS_WARN_THROTTLE(5.0, "Dropping old multi-fisheye group; mapping cannot keep up");
      }
      sig_buffer.notify_all();
    }
}

bool LIVMapper::sync_packages(LidarMeasureGroup &meas)
{
  if (lid_raw_data_buffer.empty() && lidar_en) return false;
  if (img_buffer.empty() && img_en) return false;
  if (imu_buffer.empty() && imu_en) return false;

  switch (slam_mode_)
  {
  case ONLY_LIO:
  {
    if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lid_header_time_buffer.front();
    if (!lidar_pushed)
    {
      // If not push the lidar into measurement data buffer
      meas.lidar = lid_raw_data_buffer.front(); // push the first lidar topic
      if (meas.lidar->points.size() <= 1) return false;

      meas.lidar_frame_beg_time = lid_header_time_buffer.front();                                                // generate lidar_frame_beg_time
      meas.lidar_frame_end_time = meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000); // calc lidar scan end time
      meas.pcl_proc_cur = meas.lidar;
      lidar_pushed = true;                                                                                       // flag
    }

    if (imu_en && last_timestamp_imu < meas.lidar_frame_end_time)
    { // waiting imu message needs to be
      // larger than _lidar_frame_end_time,
      // make sure complete propagate.
      // ROS_ERROR("out sync");
      return false;
    }

    struct MeasureGroup m; // standard method to keep imu message.

    m.imu.clear();
    m.lio_time = meas.lidar_frame_end_time;
    mtx_buffer.lock();
    while (!imu_buffer.empty())
    {
      if (imu_buffer.front()->header.stamp.toSec() > meas.lidar_frame_end_time) break;
      m.imu.push_back(imu_buffer.front());
      imu_buffer.pop_front();
    }
    lid_raw_data_buffer.pop_front();
    lid_header_time_buffer.pop_front();
    mtx_buffer.unlock();
    sig_buffer.notify_all();

    meas.lio_vio_flg = LIO; // process lidar topic, so timestamp should be lidar scan end.
    meas.measures.push_back(m);
    // ROS_INFO("ONlY HAS LiDAR and IMU, NO IMAGE!");
    lidar_pushed = false; // sync one whole lidar scan.
    return true;

    break;
  }

  case LIVO:
  {
    /*** For LIVO mode, the time of LIO update is set to be the same as VIO, LIO
     * first than VIO imediatly ***/
    EKF_STATE last_lio_vio_flg = meas.lio_vio_flg;
    // double t0 = omp_get_wtime();
    switch (last_lio_vio_flg)
    {
    // double img_capture_time = meas.lidar_frame_beg_time + exposure_time_init;
    case WAIT:
    case VIO:
    {
      // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
      double img_capture_time = img_time_buffer.front() + exposure_time_init;
      /*** has img topic, but img topic timestamp larger than lidar end time,
       * process lidar topic. After LIO update, the meas.lidar_frame_end_time
       * will be refresh. ***/
      if (meas.last_lio_update_time < 0.0) meas.last_lio_update_time = lid_header_time_buffer.front();
      // printf("[ Data Cut ] wait \n");
      // printf("[ Data Cut ] last_lio_update_time: %lf \n",
      // meas.last_lio_update_time);

      double lid_newest_time = lid_header_time_buffer.back() + lid_raw_data_buffer.back()->points.back().curvature / double(1000);
      double imu_newest_time = imu_buffer.back()->header.stamp.toSec();

      if (img_capture_time < meas.last_lio_update_time + 0.00001)
      {
        img_buffer.pop_front();
        img_group_buffer.pop_front();
        img_group_time_buffer.pop_front();
        img_time_buffer.pop_front();
        ROS_ERROR("[ Data Cut ] Throw one image frame! \n");
        return false;
      }

      if (img_capture_time > lid_newest_time || img_capture_time > imu_newest_time)
      {
        // ROS_ERROR("lost first camera frame");
        // printf("img_capture_time, lid_newest_time, imu_newest_time: %lf , %lf
        // , %lf \n", img_capture_time, lid_newest_time, imu_newest_time);
        return false;
      }

      struct MeasureGroup m;

      // printf("[ Data Cut ] LIO \n");
      // printf("[ Data Cut ] img_capture_time: %lf \n", img_capture_time);
      m.imu.clear();
      m.lio_time = img_capture_time;
      mtx_buffer.lock();
      while (!imu_buffer.empty())
      {
        if (imu_buffer.front()->header.stamp.toSec() > m.lio_time) break;

        if (imu_buffer.front()->header.stamp.toSec() > meas.last_lio_update_time) m.imu.push_back(imu_buffer.front());

        imu_buffer.pop_front();
        // printf("[ Data Cut ] imu time: %lf \n",
        // imu_buffer.front()->header.stamp.toSec());
      }
      mtx_buffer.unlock();
      sig_buffer.notify_all();

      *(meas.pcl_proc_cur) = *(meas.pcl_proc_next);
      PointCloudXYZI().swap(*meas.pcl_proc_next);

      int lid_frame_num = lid_raw_data_buffer.size();
      int max_size = meas.pcl_proc_cur->size() + 24000 * lid_frame_num;
      meas.pcl_proc_cur->reserve(max_size);
      meas.pcl_proc_next->reserve(max_size);
      // deque<PointCloudXYZI::Ptr> lidar_buffer_tmp;

      while (!lid_raw_data_buffer.empty())
      {
        if (lid_header_time_buffer.front() > img_capture_time) break;
        auto pcl(lid_raw_data_buffer.front()->points);
        double frame_header_time(lid_header_time_buffer.front());
        float max_offs_time_ms = (m.lio_time - frame_header_time) * 1000.0f;

        for (int i = 0; i < pcl.size(); i++)
        {
          auto pt = pcl[i];
          if (pcl[i].curvature < max_offs_time_ms)
          {
            pt.curvature += (frame_header_time - meas.last_lio_update_time) * 1000.0f;
            meas.pcl_proc_cur->points.push_back(pt);
          }
          else
          {
            pt.curvature += (frame_header_time - m.lio_time) * 1000.0f;
            meas.pcl_proc_next->points.push_back(pt);
          }
        }
        lid_raw_data_buffer.pop_front();
        lid_header_time_buffer.pop_front();
      }

      meas.measures.push_back(m);
      meas.lio_vio_flg = LIO;
      // meas.last_lio_update_time = m.lio_time;
      // printf("!!! meas.lio_vio_flg: %d \n", meas.lio_vio_flg);
      // printf("[ Data Cut ] pcl_proc_cur number: %d \n", meas.pcl_proc_cur
      // ->points.size()); printf("[ Data Cut ] LIO process time: %lf \n",
      // omp_get_wtime() - t0);
      return true;
    }

    case LIO:
    {
      double img_capture_time = img_time_buffer.front() + exposure_time_init;
      meas.lio_vio_flg = VIO;
      // printf("[ Data Cut ] VIO \n");
      meas.measures.clear();
      double imu_time = imu_buffer.front()->header.stamp.toSec();

      struct MeasureGroup m;
      m.vio_time = img_capture_time;
      m.lio_time = meas.last_lio_update_time;
      m.img = img_buffer.front();
      m.camera_images = img_group_buffer.front();
      m.camera_times = img_group_time_buffer.front();
      m.camera_group_time = img_time_buffer.front();
      mtx_buffer.lock();
      // while ((!imu_buffer.empty() && (imu_time < img_capture_time)))
      // {
      //   imu_time = imu_buffer.front()->header.stamp.toSec();
      //   if (imu_time > img_capture_time) break;
      //   m.imu.push_back(imu_buffer.front());
      //   imu_buffer.pop_front();
      //   printf("[ Data Cut ] imu time: %lf \n",
      //   imu_buffer.front()->header.stamp.toSec());
      // }
      img_buffer.pop_front();
      img_group_buffer.pop_front();
      img_group_time_buffer.pop_front();
      img_time_buffer.pop_front();
      mtx_buffer.unlock();
      sig_buffer.notify_all();
      meas.measures.push_back(m);
      lidar_pushed = false; // after VIO update, the _lidar_frame_end_time will be refresh.
      // printf("[ Data Cut ] VIO process time: %lf \n", omp_get_wtime() - t0);
      return true;
    }

    default:
    {
      // printf("!! WRONG EKF STATE !!");
      return false;
    }
      // return false;
    }
    break;
  }

  case ONLY_LO:
  {
    if (!lidar_pushed) 
    { 
      // If not in lidar scan, need to generate new meas
      if (lid_raw_data_buffer.empty())  return false;
      meas.lidar = lid_raw_data_buffer.front(); // push the first lidar topic
      meas.lidar_frame_beg_time = lid_header_time_buffer.front(); // generate lidar_beg_time
      meas.lidar_frame_end_time  = meas.lidar_frame_beg_time + meas.lidar->points.back().curvature / double(1000); // calc lidar scan end time
      lidar_pushed = true;             
    }
    struct MeasureGroup m; // standard method to keep imu message.
    m.lio_time = meas.lidar_frame_end_time;
    mtx_buffer.lock();
    lid_raw_data_buffer.pop_front();
    lid_header_time_buffer.pop_front();
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    lidar_pushed = false; // sync one whole lidar scan.
    meas.lio_vio_flg = LO; // process lidar topic, so timestamp should be lidar scan end.
    meas.measures.push_back(m);
    return true;
    break;
  }

  default:
  {
    printf("!! WRONG SLAM TYPE !!");
    return false;
  }
  }
  ROS_ERROR("out sync");
}

void LIVMapper::publish_img_rgb(const image_transport::Publisher &pubImage, VIOManagerPtr vio_manager)
{
  cv::Mat img_rgb = vio_manager->img_cp;
  cv_bridge::CvImage out_msg;
  out_msg.header.stamp = ros::Time::now();
  // out_msg.header.frame_id = "camera_init";
  out_msg.encoding = sensor_msgs::image_encodings::BGR8;
  out_msg.image = img_rgb;
  pubImage.publish(out_msg.toImageMsg());
}

// Provide output format for LiDAR-visual BA
void LIVMapper::publish_frame_world(const ros::Publisher &pubLaserCloudFullRes, VIOManagerPtr vio_manager)
{
  if (pcl_w_wait_pub->empty()) return;
  PointCloudXYZRGB::Ptr laserCloudWorldRGB(new PointCloudXYZRGB());
  static int pub_num = 1;
  pub_num++;

  if (LidarMeasures.lio_vio_flg == VIO)
  {
    *pcl_wait_pub += *pcl_w_wait_pub;
    if(pub_num >= pub_scan_num)
    {
      pub_num = 1;
      size_t size = pcl_wait_pub->points.size();
      laserCloudWorldRGB->reserve(size);
      // double inv_expo = _state.inv_expo_time;
      for (size_t i = 0; i < size; i++)
      {
        PointTypeRGB pointRGB;
        pointRGB.x = pcl_wait_pub->points[i].x;
        pointRGB.y = pcl_wait_pub->points[i].y;
        pointRGB.z = pcl_wait_pub->points[i].z;

        V3D p_w(pcl_wait_pub->points[i].x, pcl_wait_pub->points[i].y, pcl_wait_pub->points[i].z);
        for (const auto &camera_vio : camera_vios)
        {
          if (!camera_vio->new_frame_ || camera_vio->img_rgb.empty()) continue;
          V3D pf(camera_vio->new_frame_->w2f(p_w));
          if (camera_vio->wide_cam ? !camera_vio->wide_cam->inCone(pf, 0.0) : pf[2] <= 0.0) continue;
          V2D pc(camera_vio->new_frame_->w2c(p_w));
          if (!pc.allFinite() || !camera_vio->new_frame_->cam_->isInFrame(pc.cast<int>(), 3)) continue;
          V3F pixel = camera_vio->getInterpolatedPixel(camera_vio->img_rgb, pc);
          pointRGB.r = pixel[2];
          pointRGB.g = pixel[1];
          pointRGB.b = pixel[0];
          // pointRGB.r = pixel[2] * inv_expo; pointRGB.g = pixel[1] * inv_expo; pointRGB.b = pixel[0] * inv_expo;
          // if (pointRGB.r > 255) pointRGB.r = 255; else if (pointRGB.r < 0) pointRGB.r = 0;
          // if (pointRGB.g > 255) pointRGB.g = 255; else if (pointRGB.g < 0) pointRGB.g = 0;
          // if (pointRGB.b > 255) pointRGB.b = 255; else if (pointRGB.b < 0) pointRGB.b = 0;
          if (pf.norm() > blind_rgb_points) laserCloudWorldRGB->push_back(pointRGB);
          break;
        }
      }
    }
  }

  /*** Publish Frame ***/
  sensor_msgs::PointCloud2 laserCloudmsg;
  if (slam_mode_ == LIVO && LidarMeasures.lio_vio_flg == VIO)
  {
    pcl::toROSMsg(*laserCloudWorldRGB, laserCloudmsg);
  }
  if (slam_mode_ == ONLY_LIO || slam_mode_ == ONLY_LO)
  { 
    pcl::toROSMsg(*pcl_w_wait_pub, laserCloudmsg); 
  }
  laserCloudmsg.header.stamp = ros::Time::now(); //.fromSec(last_timestamp_lidar);
  laserCloudmsg.header.frame_id = "camera_init";
  pubLaserCloudFullRes.publish(laserCloudmsg);

  /**************** save map ****************/
  /* 1. make sure you have enough memories
  /* 2. noted that pcd save will influence the real-time performences **/
  double update_time = 0.0;
  if (LidarMeasures.lio_vio_flg == VIO) {
    update_time = LidarMeasures.measures.back().vio_time;
  } else { // LIO / LO
    update_time = LidarMeasures.measures.back().lio_time;
  }
  std::stringstream ss_time;
  ss_time << std::fixed << std::setprecision(6) << update_time;

  if (pcd_save_en)
  {
    static int scan_wait_num = 0;

    switch (pcd_save_type)
    {
      case 0: /** world frame **/
        if (slam_mode_ == LIVO)
        {
          *pcl_wait_save += *laserCloudWorldRGB;
        }
        else
        {
          *pcl_wait_save_intensity += *pcl_w_wait_pub;
        }
        if(LidarMeasures.lio_vio_flg == LIO || LidarMeasures.lio_vio_flg == LO) scan_wait_num++;
        break;

      case 1: /** body frame **/
        if (LidarMeasures.lio_vio_flg == LIO || LidarMeasures.lio_vio_flg == LO)
        {
          int size = feats_undistort->points.size();
          PointCloudXYZI::Ptr laserCloudBody(new PointCloudXYZI(size, 1));
          for (int i = 0; i < size; i++)
          {
            RGBpointBodyLidarToIMU(&feats_undistort->points[i], &laserCloudBody->points[i]);
          }
          *pcl_wait_save_intensity += *laserCloudBody;
          scan_wait_num++;
          cout << "save body frame points: " << pcl_wait_save_intensity->points.size() << endl;
        }
        pcd_save_interval = 1;
        
        break;

      default:
        pcd_save_interval = 1;
        scan_wait_num++;
        break;
    }
    if ((pcl_wait_save->size() > 0 || pcl_wait_save_intensity->size() > 0) && pcd_save_interval > 0 && scan_wait_num >= pcd_save_interval)
    {
      string all_points_dir(string(string(ROOT_DIR) + "Log/pcd/") + ss_time.str() + string(".pcd"));

      pcl::PCDWriter pcd_writer;

      cout << "current scan saved to " << all_points_dir << endl;
      if (pcl_wait_save->points.size() > 0)
      {
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save); // pcl::io::savePCDFileASCII(all_points_dir, *pcl_wait_save);
        PointCloudXYZRGB().swap(*pcl_wait_save);
      }
      if(pcl_wait_save_intensity->points.size() > 0)
      {
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_intensity);
        PointCloudXYZI().swap(*pcl_wait_save_intensity);
      }
      scan_wait_num = 0;
    }
    
    if(LidarMeasures.lio_vio_flg == LIO || LidarMeasures.lio_vio_flg == LO)
    {
      Eigen::Quaterniond q(_state.rot_end);
      fout_lidar_pos << std::fixed << std::setprecision(6);
      fout_lidar_pos <<  LidarMeasures.measures.back().lio_time << " " << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " " << q.x() << " " << q.y() << " " << q.z()
          << " " << q.w() << " " << endl;
    }
  }
  if (img_save_en && LidarMeasures.lio_vio_flg == VIO)
  {
    static int img_wait_num = 0;
    img_wait_num++;

    if (img_save_interval > 0 && img_wait_num >= img_save_interval)
    {
      imwrite(string(string(ROOT_DIR) + "Log/image/") + ss_time.str() + string(".png"), vio_manager->img_rgb);
      
      Eigen::Quaterniond q(_state.rot_end);
      fout_visual_pos << std::fixed << std::setprecision(6);
      fout_visual_pos << LidarMeasures.measures.back().vio_time << " " << _state.pos_end[0] << " " << _state.pos_end[1] << " " << _state.pos_end[2] << " "
            << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
      img_wait_num = 0;
    }
  }

  if(laserCloudWorldRGB->size() > 0)  PointCloudXYZI().swap(*pcl_wait_pub); 
  if(LidarMeasures.lio_vio_flg == VIO)  PointCloudXYZI().swap(*pcl_w_wait_pub);
}

void LIVMapper::publish_visual_sub_map(const ros::Publisher &pubSubVisualMap)
{
  PointCloudXYZI::Ptr laserCloudFullRes(visual_sub_map);
  int size = laserCloudFullRes->points.size(); if (size == 0) return;
  PointCloudXYZI::Ptr sub_pcl_visual_map_pub(new PointCloudXYZI());
  *sub_pcl_visual_map_pub = *laserCloudFullRes;
  if (1)
  {
    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*sub_pcl_visual_map_pub, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time::now();
    laserCloudmsg.header.frame_id = "camera_init";
    pubSubVisualMap.publish(laserCloudmsg);
  }
}

void LIVMapper::publish_effect_world(const ros::Publisher &pubLaserCloudEffect, const std::vector<PointToPlane> &ptpl_list)
{
  int effect_feat_num = ptpl_list.size();
  PointCloudXYZI::Ptr laserCloudWorld(new PointCloudXYZI(effect_feat_num, 1));
  for (int i = 0; i < effect_feat_num; i++)
  {
    laserCloudWorld->points[i].x = ptpl_list[i].point_w_[0];
    laserCloudWorld->points[i].y = ptpl_list[i].point_w_[1];
    laserCloudWorld->points[i].z = ptpl_list[i].point_w_[2];
  }
  sensor_msgs::PointCloud2 laserCloudFullRes3;
  pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
  laserCloudFullRes3.header.stamp = ros::Time::now();
  laserCloudFullRes3.header.frame_id = "camera_init";
  pubLaserCloudEffect.publish(laserCloudFullRes3);
}

template <typename T> void LIVMapper::set_posestamp(T &out)
{
  out.position.x = _state.pos_end(0);
  out.position.y = _state.pos_end(1);
  out.position.z = _state.pos_end(2);
  out.orientation.x = geoQuat.x;
  out.orientation.y = geoQuat.y;
  out.orientation.z = geoQuat.z;
  out.orientation.w = geoQuat.w;
}

void LIVMapper::publish_odometry(const ros::Publisher &pubOdomAftMapped)
{
  odomAftMapped.header.frame_id = "camera_init";
  odomAftMapped.child_frame_id = "aft_mapped";
  odomAftMapped.header.stamp = ros::Time::now(); //.ros::Time()fromSec(last_timestamp_lidar);
  set_posestamp(odomAftMapped.pose.pose);

  static tf::TransformBroadcaster br;
  tf::Transform transform;
  tf::Quaternion q;
  transform.setOrigin(tf::Vector3(_state.pos_end(0), _state.pos_end(1), _state.pos_end(2)));
  q.setW(geoQuat.w);
  q.setX(geoQuat.x);
  q.setY(geoQuat.y);
  q.setZ(geoQuat.z);
  transform.setRotation(q);
  br.sendTransform( tf::StampedTransform(transform, odomAftMapped.header.stamp, "camera_init", "aft_mapped") );
  pubOdomAftMapped.publish(odomAftMapped);
}

void LIVMapper::publish_mavros(const ros::Publisher &mavros_pose_publisher)
{
  msg_body_pose.header.stamp = ros::Time::now();
  msg_body_pose.header.frame_id = "camera_init";
  set_posestamp(msg_body_pose.pose);
  mavros_pose_publisher.publish(msg_body_pose);
}

void LIVMapper::publish_path(const ros::Publisher pubPath)
{
  set_posestamp(msg_body_pose.pose);
  msg_body_pose.header.stamp = ros::Time::now();
  msg_body_pose.header.frame_id = "camera_init";
  path.poses.push_back(msg_body_pose);
  pubPath.publish(path);
}

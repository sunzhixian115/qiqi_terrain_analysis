// Copyright 2024 Hongbiao Zhu
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Original work based on sensor_scan_generation package by Hongbiao Zhu.

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>


#include "nav_msgs/msg/odometry.hpp"
#include "pcl/filters/voxel_grid.h"
#include "pcl/point_cloud.h"
#include "pcl/point_types.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

double scanVoxelSize = 0.05;//扫描体素大小
double decayTime = 2.0;//远场衰减时间
double noDecayDis = 4.0;//近场距离阈值
double nearFieldMaxAge = 2.0;//近场最大生命周期
int maxCachedPointsPerTerrainVoxel = 4000;//每个地形体素的缓存上限
bool enableVisibilityClearing = false;//第一版仅预留可见性清除接口
int visibilityConfirmFrames = 2;//预留参数
double visibilityRangeMargin = 0.15;//预留参数
double clearingDis = 8.0;//清除距离
bool clearingCloud = false;//是否清除云云
bool useSorting = true;//是否使用排序
double quantileZ = 0.25;//Z值分位数
bool considerDrop = false;//是否考虑掉落点
bool limitGroundLift = false;//是否限制地面高度
double maxGroundLift = 0.15;//最大地面高度
bool clearDyObs = false;//是否清除动态障碍物
double minDyObsDis = 0.3; //最小动态障碍物距离
double minDyObsAngle = 0;//最小动态障碍物角度
double minDyObsRelZ = -0.5; //最小动态障碍物相对高度
double absDyObsRelZThre = 0.2; //动态障碍物相对高度阈值
double minDyObsVFOV = -16.0;//最小动态障碍物VFOV
double maxDyObsVFOV = 16.0;//最大动态障碍物VFOV
int minDyObsPointNum = 1;//最小动态障碍物点数
bool noDataObstacle = false;//是否考虑无数据障碍物
int noDataBlockSkipNum = 0;//无数据块跳过次数
int minBlockPointNum = 10;//最小块点数
double vehicleHeight = 1.5;//车辆高度
int voxelPointUpdateThre = 100;//体素点更新阈值
double voxelTimeUpdateThre = 2.0;//体素时间更新阈值
double minRelZ = -1.5;//最小相对高度
double maxRelZ = 0.2;//最大相对高度
double disRatioZ = 0.2;//距离比例
bool useLocalPlaneFit = true;//是否启用局部地面平面拟合
double planeFitRadius = 0.6;//局部拟合半径
int planeFitMinPoints = 6;//最少拟合点数
double planeFitMaxSlopeDeg = 35.0;//最大坡度
double planeFitResidualThreshold = 0.08;//拟合残差阈值

//地形体素参数
float terrainVoxelSize = 1.0;//地形体素大小
int terrainVoxelShiftX = 0;//地形体素偏移X
int terrainVoxelShiftY = 0;//地形体素偏移Y
const int terrainVoxelWidth = 21;//地形体素宽度
int terrainVoxelHalfWidth = (terrainVoxelWidth - 1) / 2;//地形体素半宽度
constexpr int kTerrainVoxelNum = terrainVoxelWidth * terrainVoxelWidth;//地形体素数量

//平面体素参数
float planarVoxelSize = 0.2;//平面体素大小
const int planarVoxelWidth = 51;//平面体素宽度
int planarVoxelHalfWidth = (planarVoxelWidth - 1) / 2;//平面体素半宽度
constexpr int kPlanarVoxelNum = planarVoxelWidth * planarVoxelWidth;//平面体素数量

pcl::PointCloud<pcl::PointXYZI>::Ptr
    laserCloud(new pcl::PointCloud<pcl::PointXYZI>());//点云
pcl::PointCloud<pcl::PointXYZI>::Ptr
    laserCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());//点云裁剪
pcl::PointCloud<pcl::PointXYZI>::Ptr
    laserCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());//点云下采样
pcl::PointCloud<pcl::PointXYZI>::Ptr
    terrainCloud(new pcl::PointCloud<pcl::PointXYZI>());//地形点云
pcl::PointCloud<pcl::PointXYZI>::Ptr
    terrainCloudElev(new pcl::PointCloud<pcl::PointXYZI>());//地形点云高度
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloud[kTerrainVoxelNum];//地形体素点云

int terrainVoxelUpdateNum[kTerrainVoxelNum] = {0};//地形体素点更新次数
float terrainVoxelUpdateTime[kTerrainVoxelNum] = {0};//地形体素点更新时间
float planarVoxelElev[kPlanarVoxelNum] = {0};//平面体素高度
int planarVoxelEdge[kPlanarVoxelNum] = {0};//平面体素边
int planarVoxelDyObs[kPlanarVoxelNum] = {0};//平面体素动态障碍物
std::vector<float> planarPointElev[kPlanarVoxelNum];//平面体素点高度
std::vector<float> planarPlaneA(kPlanarVoxelNum, 0.0f);//局部平面 z=a*x+b*y+c
std::vector<float> planarPlaneB(kPlanarVoxelNum, 0.0f);
std::vector<float> planarPlaneC(kPlanarVoxelNum, 0.0f);
std::vector<bool> planarPlaneValid(kPlanarVoxelNum, false);
std::vector<bool> planarVoxelGroundValid(kPlanarVoxelNum, false);

builtin_interfaces::msg::Time laserCloudStamp;
double laserCloudTime = 0;//点云时间
bool newlaserCloud = false;//是否新点云

double systemInitTime = 0;//系统初始化时间
bool systemInited = false;//是否初始化
int noDataInited = 0;//无数据初始化次数

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;//车辆姿态
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;//车辆位置
float vehicleXRec = 0, vehicleYRec = 0;//车辆位置记录位置

float sinVehicleRoll = 0, cosVehicleRoll = 0;//车辆姿态sin
float sinVehiclePitch = 0, cosVehiclePitch = 0;//车辆姿态cos
float sinVehicleYaw = 0, cosVehicleYaw = 0;//车辆姿态sin

pcl::VoxelGrid<pcl::PointXYZI> downSizeFilter;//点云下采样滤波器

bool finiteParameter(double value) {
  return std::isfinite(value);
}

void fitLocalGroundPlane(int targetIndex) {
  planarPlaneValid[targetIndex] = false;
  if (!useLocalPlaneFit) {
    return;
  }

  const int targetX = targetIndex / planarVoxelWidth;
  const int targetY = targetIndex % planarVoxelWidth;
  const float targetCenterX =
      static_cast<float>(targetX - planarVoxelHalfWidth) * planarVoxelSize;
  const float targetCenterY =
      static_cast<float>(targetY - planarVoxelHalfWidth) * planarVoxelSize;
  const float radiusSquared = static_cast<float>(planeFitRadius * planeFitRadius);

  std::vector<Eigen::Vector3f> samples;
  const int radiusCells = static_cast<int>(std::ceil(planeFitRadius / planarVoxelSize));
  samples.reserve(static_cast<size_t>((2 * radiusCells + 1) * (2 * radiusCells + 1)));
  for (int ix = std::max(0, targetX - radiusCells);
       ix <= std::min(planarVoxelWidth - 1, targetX + radiusCells); ++ix) {
    for (int iy = std::max(0, targetY - radiusCells);
         iy <= std::min(planarVoxelWidth - 1, targetY + radiusCells); ++iy) {
      const int index = planarVoxelWidth * ix + iy;
      if (!planarVoxelGroundValid[index] ||
          !std::isfinite(planarVoxelElev[index])) {
        continue;
      }
      const float x = static_cast<float>(ix - planarVoxelHalfWidth) * planarVoxelSize;
      const float y = static_cast<float>(iy - planarVoxelHalfWidth) * planarVoxelSize;
      const float dx = x - targetCenterX;
      const float dy = y - targetCenterY;
      if (dx * dx + dy * dy <= radiusSquared) {
        samples.emplace_back(x, y, planarVoxelElev[index]);
      }
    }
  }

  if (static_cast<int>(samples.size()) < planeFitMinPoints) {
    return;
  }

  Eigen::Matrix3f normal = Eigen::Matrix3f::Zero();
  Eigen::Vector3f rhs = Eigen::Vector3f::Zero();
  for (const auto &sample : samples) {
    const Eigen::Vector3f row(sample.x(), sample.y(), 1.0f);
    normal += row * row.transpose();
    rhs += row * sample.z();
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eigensolver(normal);
  if (eigensolver.info() != Eigen::Success ||
      eigensolver.eigenvalues()(0) < 1e-6f) {
    return;
  }

  const Eigen::Vector3f coefficients = normal.ldlt().solve(rhs);
  if (!coefficients.allFinite()) {
    return;
  }

  const double slopeDeg =
      std::atan(std::sqrt(coefficients.x() * coefficients.x() +
                           coefficients.y() * coefficients.y())) *
      180.0 / M_PI;
  if (!std::isfinite(slopeDeg) || slopeDeg > planeFitMaxSlopeDeg) {
    return;
  }

  double squaredResidual = 0.0;
  for (const auto &sample : samples) {
    const float predicted = coefficients.x() * sample.x() +
                            coefficients.y() * sample.y() + coefficients.z();
    const double residual = static_cast<double>(sample.z() - predicted);
    squaredResidual += residual * residual;
  }
  const double rmsResidual = std::sqrt(squaredResidual / samples.size());
  if (!std::isfinite(rmsResidual) ||
      rmsResidual > planeFitResidualThreshold) {
    return;
  }

  planarPlaneA[targetIndex] = coefficients.x();
  planarPlaneB[targetIndex] = coefficients.y();
  planarPlaneC[targetIndex] = coefficients.z();
  planarPlaneValid[targetIndex] = true;
}

void trimTerrainVoxel(pcl::PointCloud<pcl::PointXYZI>::Ptr cloud) {
  if (maxCachedPointsPerTerrainVoxel <= 0 ||
      static_cast<int>(cloud->points.size()) <= maxCachedPointsPerTerrainVoxel) {
    return;
  }

  std::stable_sort(
      cloud->points.begin(), cloud->points.end(),
      [](const pcl::PointXYZI &lhs, const pcl::PointXYZI &rhs) {
        return lhs.intensity > rhs.intensity;
      });
  cloud->points.resize(static_cast<size_t>(maxCachedPointsPerTerrainVoxel));
  std::reverse(cloud->points.begin(), cloud->points.end());
}

// 状态估计回调函数
// @param odom 里程计消息
void odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr odom) {
  double roll, pitch, yaw;
  geometry_msgs::msg::Quaternion geoQuat = odom->pose.pose.orientation;//车辆姿态
  tf2::Matrix3x3(tf2::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w))
      .getRPY(roll, pitch, yaw);//获取姿态

  vehicleRoll = roll;//车辆姿态roll
  vehiclePitch = pitch;//车辆姿态pitch
  vehicleYaw = yaw;//车辆姿态yaw
  vehicleX = odom->pose.pose.position.x;//车辆位置x
  vehicleY = odom->pose.pose.position.y;//车辆位置y
  vehicleZ = odom->pose.pose.position.z;//车辆位置z

  sinVehicleRoll = sin(vehicleRoll);//车辆姿态sin
  cosVehicleRoll = cos(vehicleRoll);//车辆姿态cos
  sinVehiclePitch = sin(vehiclePitch);//车辆姿态sin
  cosVehiclePitch = cos(vehiclePitch);//车辆姿态cos
  sinVehicleYaw = sin(vehicleYaw);//车辆姿态sin
  cosVehicleYaw = cos(vehicleYaw);//车辆姿态cos

  if (noDataInited == 0) {//如果无数据初始化次数为0
    vehicleXRec = vehicleX;
    vehicleYRec = vehicleY;
    noDataInited = 1;//初始化次数增加1
  }
  if (noDataInited == 1) {
    float dis = sqrt((vehicleX - vehicleXRec) * (vehicleX - vehicleXRec) +
                     (vehicleY - vehicleYRec) * (vehicleY - vehicleYRec));//计算距离
    if (dis >= noDecayDis)
      noDataInited = 2;//初始化次数为2
  }
}

// 点云回调函数
// @param laserCloud2 点云消息
void laserCloudHandler(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr laserCloud2) {
  laserCloudStamp = laserCloud2->header.stamp;
  laserCloudTime = rclcpp::Time(laserCloudStamp).seconds();//点云时间
  if (!systemInited) {//如果未初始化
    systemInitTime = laserCloudTime;//系统初始化时间
    systemInited = true;//初始化
  }

  laserCloud->clear();//清空点云
  pcl::fromROSMsg(*laserCloud2, *laserCloud);//转换为点云

  pcl::PointXYZI point;
  laserCloudCrop->clear();//清空点云裁剪
  int laserCloudSize = laserCloud->points.size();//点云数量
  for (int i = 0; i < laserCloudSize; i++) {
    point = laserCloud->points[i];

    float pointX = point.x;
    float pointY = point.y;
    float pointZ = point.z;

    float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) +
                     (pointY - vehicleY) * (pointY - vehicleY));
    if (pointZ - vehicleZ > minRelZ - disRatioZ * dis &&
        pointZ - vehicleZ < maxRelZ + disRatioZ * dis &&
        dis < terrainVoxelSize * (terrainVoxelHalfWidth + 1)) {//如果点在体素内
      point.x = pointX;
      point.y = pointY;
      point.z = pointZ;
      point.intensity = laserCloudTime - systemInitTime;//点云时间
      laserCloudCrop->push_back(point);//添加点云裁剪
    }
  }

  newlaserCloud = true;//是否新点云
}

// 指杆回调函数
//@param joy 指杆消息
void joystickHandler(const sensor_msgs::msg::Joy::ConstSharedPtr joy) {
  if (joy->buttons[5] > 0.5) {
    noDataInited = 0;
    clearingCloud = true;
  }
}

// 点云清除回调函数
//@param dis 点云清除距离
void clearingHandler(const std_msgs::msg::Float32::ConstSharedPtr dis) {
  noDataInited = 0;
  clearingDis = dis->data;
  clearingCloud = true;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto nh = rclcpp::Node::make_shared("terrainAnalysis");

  nh->declare_parameter<double>("scanVoxelSize", scanVoxelSize);
  nh->declare_parameter<double>("decayTime", decayTime);
  nh->declare_parameter<double>("noDecayDis", noDecayDis);
  nh->declare_parameter<double>("clearingDis", clearingDis);
  nh->declare_parameter<bool>("useSorting", useSorting);
  nh->declare_parameter<double>("quantileZ", quantileZ);
  nh->declare_parameter<bool>("considerDrop", considerDrop);
  nh->declare_parameter<bool>("limitGroundLift", limitGroundLift);
  nh->declare_parameter<double>("maxGroundLift", maxGroundLift);
  nh->declare_parameter<bool>("clearDyObs", clearDyObs);
  nh->declare_parameter<double>("minDyObsDis", minDyObsDis);
  nh->declare_parameter<double>("minDyObsAngle", minDyObsAngle);
  nh->declare_parameter<double>("minDyObsRelZ", minDyObsRelZ);
  nh->declare_parameter<double>("absDyObsRelZThre", absDyObsRelZThre);
  nh->declare_parameter<double>("minDyObsVFOV", minDyObsVFOV);
  nh->declare_parameter<double>("maxDyObsVFOV", maxDyObsVFOV);
  nh->declare_parameter<int>("minDyObsPointNum", minDyObsPointNum);
  nh->declare_parameter<bool>("noDataObstacle", noDataObstacle);
  nh->declare_parameter<int>("noDataBlockSkipNum", noDataBlockSkipNum);
  nh->declare_parameter<int>("minBlockPointNum", minBlockPointNum);
  nh->declare_parameter<double>("vehicleHeight", vehicleHeight);
  nh->declare_parameter<int>("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->declare_parameter<double>("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->declare_parameter<double>("minRelZ", minRelZ);
  nh->declare_parameter<double>("maxRelZ", maxRelZ);
  nh->declare_parameter<double>("disRatioZ", disRatioZ);
  nh->declare_parameter<double>("nearFieldMaxAge", nearFieldMaxAge);
  nh->declare_parameter<int>("maxCachedPointsPerTerrainVoxel", maxCachedPointsPerTerrainVoxel);
  nh->declare_parameter<bool>("enableVisibilityClearing", enableVisibilityClearing);
  nh->declare_parameter<int>("visibilityConfirmFrames", visibilityConfirmFrames);
  nh->declare_parameter<double>("visibilityRangeMargin", visibilityRangeMargin);
  nh->declare_parameter<bool>("useLocalPlaneFit", useLocalPlaneFit);
  nh->declare_parameter<double>("planeFitRadius", planeFitRadius);
  nh->declare_parameter<int>("planeFitMinPoints", planeFitMinPoints);
  nh->declare_parameter<double>("planeFitMaxSlopeDeg", planeFitMaxSlopeDeg);
  nh->declare_parameter<double>("planeFitResidualThreshold", planeFitResidualThreshold);

  nh->get_parameter("scanVoxelSize", scanVoxelSize);
  nh->get_parameter("decayTime", decayTime);
  nh->get_parameter("noDecayDis", noDecayDis);
  nh->get_parameter("clearingDis", clearingDis);
  nh->get_parameter("useSorting", useSorting);
  nh->get_parameter("quantileZ", quantileZ);
  nh->get_parameter("considerDrop", considerDrop);
  nh->get_parameter("limitGroundLift", limitGroundLift);
  nh->get_parameter("maxGroundLift", maxGroundLift);
  nh->get_parameter("clearDyObs", clearDyObs);
  nh->get_parameter("minDyObsDis", minDyObsDis);
  nh->get_parameter("minDyObsAngle", minDyObsAngle);
  nh->get_parameter("minDyObsRelZ", minDyObsRelZ);
  nh->get_parameter("absDyObsRelZThre", absDyObsRelZThre);
  nh->get_parameter("minDyObsVFOV", minDyObsVFOV);
  nh->get_parameter("maxDyObsVFOV", maxDyObsVFOV);
  nh->get_parameter("minDyObsPointNum", minDyObsPointNum);
  nh->get_parameter("noDataObstacle", noDataObstacle);
  nh->get_parameter("noDataBlockSkipNum", noDataBlockSkipNum);
  nh->get_parameter("minBlockPointNum", minBlockPointNum);
  nh->get_parameter("vehicleHeight", vehicleHeight);
  nh->get_parameter("voxelPointUpdateThre", voxelPointUpdateThre);
  nh->get_parameter("voxelTimeUpdateThre", voxelTimeUpdateThre);
  nh->get_parameter("minRelZ", minRelZ);
  nh->get_parameter("maxRelZ", maxRelZ);
  nh->get_parameter("disRatioZ", disRatioZ);
  nh->get_parameter("nearFieldMaxAge", nearFieldMaxAge);
  nh->get_parameter("maxCachedPointsPerTerrainVoxel", maxCachedPointsPerTerrainVoxel);
  nh->get_parameter("enableVisibilityClearing", enableVisibilityClearing);
  nh->get_parameter("visibilityConfirmFrames", visibilityConfirmFrames);
  nh->get_parameter("visibilityRangeMargin", visibilityRangeMargin);
  nh->get_parameter("useLocalPlaneFit", useLocalPlaneFit);
  nh->get_parameter("planeFitRadius", planeFitRadius);
  nh->get_parameter("planeFitMinPoints", planeFitMinPoints);
  nh->get_parameter("planeFitMaxSlopeDeg", planeFitMaxSlopeDeg);
  nh->get_parameter("planeFitResidualThreshold", planeFitResidualThreshold);

  if (!finiteParameter(nearFieldMaxAge) || nearFieldMaxAge < decayTime) {
    RCLCPP_WARN(nh->get_logger(),
      "nearFieldMaxAge must be finite and >= decayTime; using decayTime %.3f",
      decayTime);
    nearFieldMaxAge = decayTime;
  }
  maxCachedPointsPerTerrainVoxel = std::max(1, maxCachedPointsPerTerrainVoxel);
  visibilityConfirmFrames = std::max(1, visibilityConfirmFrames);
  if (!finiteParameter(planeFitRadius) || planeFitRadius <= 0.0) {
    planeFitRadius = 0.6;
  }
  planeFitMinPoints = std::max(3, planeFitMinPoints);
  planeFitMaxSlopeDeg = std::max(0.0, planeFitMaxSlopeDeg);
  planeFitResidualThreshold = std::max(0.0, planeFitResidualThreshold);

  auto subOdometry = nh->create_subscription<nav_msgs::msg::Odometry>(
      "lidar_odometry", 5, odometryHandler);//订阅里程计消息

  auto subLaserCloud = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
      "registered_scan", 5, laserCloudHandler);//订阅点云消息

  auto subJoystick =
      nh->create_subscription<sensor_msgs::msg::Joy>("joy", 5, joystickHandler);//订阅杆消息

  auto subClearing = nh->create_subscription<std_msgs::msg::Float32>(
      "map_clearing", 5, clearingHandler);//订阅点云清除距离消息

  auto pubLaserCloud =
      nh->create_publisher<sensor_msgs::msg::PointCloud2>("terrain_map", 2);//发布点云消息

  for (int i = 0; i < kTerrainVoxelNum; i++) {//初始化点云
    terrainVoxelCloud[i].reset(new pcl::PointCloud<pcl::PointXYZI>());//初始化点云
  }

  downSizeFilter.setLeafSize(scanVoxelSize, scanVoxelSize, scanVoxelSize);//设置下采样大小

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(nh);
  rclcpp::Rate rate(100);//设置循环频率
  while (rclcpp::ok()) {//主循环
    executor.spin_some();
    if (!rclcpp::ok()) {
      break;
    }
    if (newlaserCloud) {//如果有新的点云
      newlaserCloud = false;

      // 地形点云滚动
      float terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;//X坐标等于地形点云大小乘以地形点云偏移量
      float terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;//Y坐标等于地形点云大小乘以地形点云偏移量

      while (vehicleX - terrainVoxelCenX < -terrainVoxelSize) {//如果车辆在地形点云左侧
        for (int indY = 0; indY < terrainVoxelWidth; indY++) {//遍历地形点云宽度
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) +
                                indY];//获取地形点云的最后一个点云
          for (int indX = terrainVoxelWidth - 1; indX >= 1; indX--) {//遍历地形点云宽度
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * (indX - 1) + indY];//将当前点云赋值给前一个点云
          }
          terrainVoxelCloud[indY] = terrainVoxelCloudPtr;//将最后一个点云赋值给当前点云
          terrainVoxelCloud[indY]->clear();//清空当前点云
        }
        terrainVoxelShiftX--;//更新地形点云偏移量
        terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;//更新地形点云中心坐标
      }

      while (vehicleX - terrainVoxelCenX > terrainVoxelSize) {
        for (int indY = 0; indY < terrainVoxelWidth; indY++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[indY];
          for (int indX = 0; indX < terrainVoxelWidth - 1; indX++) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * (indX + 1) + indY];
          }
          terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) +
                            indY] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * (terrainVoxelWidth - 1) + indY]
              ->clear();
        }
        terrainVoxelShiftX++;
        terrainVoxelCenX = terrainVoxelSize * terrainVoxelShiftX;
      }

      while (vehicleY - terrainVoxelCenY < -terrainVoxelSize) {
        for (int indX = 0; indX < terrainVoxelWidth; indX++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[terrainVoxelWidth * indX +
                                (terrainVoxelWidth - 1)];
          for (int indY = terrainVoxelWidth - 1; indY >= 1; indY--) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * indX + (indY - 1)];
          }
          terrainVoxelCloud[terrainVoxelWidth * indX] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * indX]->clear();
        }
        terrainVoxelShiftY--;
        terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
      }

      while (vehicleY - terrainVoxelCenY > terrainVoxelSize) {
        for (int indX = 0; indX < terrainVoxelWidth; indX++) {
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[terrainVoxelWidth * indX];
          for (int indY = 0; indY < terrainVoxelWidth - 1; indY++) {
            terrainVoxelCloud[terrainVoxelWidth * indX + indY] =
                terrainVoxelCloud[terrainVoxelWidth * indX + (indY + 1)];
          }
          terrainVoxelCloud[terrainVoxelWidth * indX +
                            (terrainVoxelWidth - 1)] = terrainVoxelCloudPtr;
          terrainVoxelCloud[terrainVoxelWidth * indX + (terrainVoxelWidth - 1)]
              ->clear();
        }
        terrainVoxelShiftY++;
        terrainVoxelCenY = terrainVoxelSize * terrainVoxelShiftY;
      }

      // 地形点云更新
      pcl::PointXYZI point;
      int laserCloudCropSize = laserCloudCrop->points.size();
      for (int i = 0; i < laserCloudCropSize; i++) {
        point = laserCloudCrop->points[i];

        int indX =
            static_cast<int>((point.x - vehicleX + terrainVoxelSize / 2) /
                             terrainVoxelSize) +
            terrainVoxelHalfWidth;//计算点云在地形点云中的索引
        int indY =
            static_cast<int>((point.y - vehicleY + terrainVoxelSize / 2) /
                             terrainVoxelSize) +
            terrainVoxelHalfWidth;//计算点云在地形点云中的索引

        if (point.x - vehicleX + terrainVoxelSize / 2 < 0)//如果点云在地形点云左侧
          indX--;
        if (point.y - vehicleY + terrainVoxelSize / 2 < 0)//如果点云在地形点云下方
          indY--;

        if (indX >= 0 && indX < terrainVoxelWidth && indY >= 0 &&
            indY < terrainVoxelWidth) {//如果点云在地形点云范围内
          terrainVoxelCloud[terrainVoxelWidth * indX + indY]->push_back(point);//将点云添加到当前点云
          terrainVoxelUpdateNum[terrainVoxelWidth * indX + indY]++;//更新当前点云的更新次数
        }
      }

      for (int ind = 0; ind < kTerrainVoxelNum; ind++) {//遍历所有地形点云
        if (terrainVoxelUpdateNum[ind] >= voxelPointUpdateThre ||
            laserCloudTime - systemInitTime - terrainVoxelUpdateTime[ind] >=
                voxelTimeUpdateThre ||
            clearingCloud) {//如果点云更新次数超过阈值或时间超过阈值或需要清除点云
          pcl::PointCloud<pcl::PointXYZI>::Ptr terrainVoxelCloudPtr =
              terrainVoxelCloud[ind];//获取当前点云的指针

          laserCloudDwz->clear();
          downSizeFilter.setInputCloud(terrainVoxelCloudPtr);//设置输入点云为当前点云
          downSizeFilter.filter(*laserCloudDwz);//进行下采样

          terrainVoxelCloudPtr->clear();//清空当前点云
          int laserCloudDwzSize = laserCloudDwz->points.size();
          for (int i = 0; i < laserCloudDwzSize; i++) {
            point = laserCloudDwz->points[i];
            float dis = sqrt((point.x - vehicleX) * (point.x - vehicleX) +
                             (point.y - vehicleY) * (point.y - vehicleY));
            const double pointAge = laserCloudTime - systemInitTime - point.intensity;
            const double maxPointAge = dis < noDecayDis ? nearFieldMaxAge : decayTime;
            if (point.z - vehicleZ > minRelZ - disRatioZ * dis &&
                point.z - vehicleZ < maxRelZ + disRatioZ * dis &&
                pointAge >= 0.0 && pointAge < maxPointAge &&
                !(dis < clearingDis && clearingCloud)) {
              terrainVoxelCloudPtr->push_back(point);
            }
          }

          trimTerrainVoxel(terrainVoxelCloudPtr);
          terrainVoxelUpdateNum[ind] = 0;
          terrainVoxelUpdateTime[ind] = laserCloudTime - systemInitTime;
        }
      }

      terrainCloud->clear();
      for (int indX = terrainVoxelHalfWidth - 5;
           indX <= terrainVoxelHalfWidth + 5; indX++) {
        for (int indY = terrainVoxelHalfWidth - 5;
             indY <= terrainVoxelHalfWidth + 5; indY++) {
          *terrainCloud += *terrainVoxelCloud[terrainVoxelWidth * indX + indY];
        }
      }

      // 计算平面点云的海拔
      for (int i = 0; i < kPlanarVoxelNum; i++) {
        planarVoxelElev[i] = 0;
        planarPlaneA[i] = 0.0f;
        planarPlaneB[i] = 0.0f;
        planarPlaneC[i] = 0.0f;
        planarPlaneValid[i] = false;
        planarVoxelGroundValid[i] = false;
        planarVoxelEdge[i] = 0;
        planarVoxelDyObs[i] = 0;
        planarPointElev[i].clear();
      }

      int terrainCloudSize = terrainCloud->points.size();
      for (int i = 0; i < terrainCloudSize; i++) {
        point = terrainCloud->points[i];

        int indX = static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) /
                                    planarVoxelSize) +
                   planarVoxelHalfWidth;
        int indY = static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) /
                                    planarVoxelSize) +
                   planarVoxelHalfWidth;

        if (point.x - vehicleX + planarVoxelSize / 2 < 0)
          indX--;
        if (point.y - vehicleY + planarVoxelSize / 2 < 0)
          indY--;

        if (point.z - vehicleZ > minRelZ && point.z - vehicleZ < maxRelZ) {
          for (int dX = -1; dX <= 1; dX++) {
            for (int dY = -1; dY <= 1; dY++) {
              if (indX + dX >= 0 && indX + dX < planarVoxelWidth &&
                  indY + dY >= 0 && indY + dY < planarVoxelWidth) {
                planarPointElev[planarVoxelWidth * (indX + dX) + indY + dY]
                    .push_back(point.z);
              }
            }
          }
        }

        if (clearDyObs) {
          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 &&
              indY < planarVoxelWidth) {
            float pointX1 = point.x - vehicleX;
            float pointY1 = point.y - vehicleY;
            float pointZ1 = point.z - vehicleZ;

            float dis1 = sqrt(pointX1 * pointX1 + pointY1 * pointY1);
            if (dis1 > minDyObsDis) {
              float angle1 = atan2(pointZ1 - minDyObsRelZ, dis1) * 180.0 / M_PI;
              if (angle1 > minDyObsAngle) {
                float pointX2 =
                    pointX1 * cosVehicleYaw + pointY1 * sinVehicleYaw;
                float pointY2 =
                    -pointX1 * sinVehicleYaw + pointY1 * cosVehicleYaw;
                float pointZ2 = pointZ1;

                float pointX3 =
                    pointX2 * cosVehiclePitch - pointZ2 * sinVehiclePitch;
                float pointY3 = pointY2;
                float pointZ3 =
                    pointX2 * sinVehiclePitch + pointZ2 * cosVehiclePitch;

                float pointX4 = pointX3;
                float pointY4 =
                    pointY3 * cosVehicleRoll + pointZ3 * sinVehicleRoll;
                float pointZ4 =
                    -pointY3 * sinVehicleRoll + pointZ3 * cosVehicleRoll;

                float dis4 = sqrt(pointX4 * pointX4 + pointY4 * pointY4);
                float angle4 = atan2(pointZ4, dis4) * 180.0 / M_PI;
                if ((angle4 > minDyObsVFOV && angle4 < maxDyObsVFOV) ||
                    fabs(pointZ4) < absDyObsRelZThre) {
                  planarVoxelDyObs[planarVoxelWidth * indX + indY]++;
                }
              }
            } else {
              planarVoxelDyObs[planarVoxelWidth * indX + indY] +=
                  minDyObsPointNum;
            }
          }
        }
      }

      if (clearDyObs) {
        for (int i = 0; i < laserCloudCropSize; i++) {
          point = laserCloudCrop->points[i];

          int indX =
              static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) /
                               planarVoxelSize) +
              planarVoxelHalfWidth;
          int indY =
              static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) /
                               planarVoxelSize) +
              planarVoxelHalfWidth;

          if (point.x - vehicleX + planarVoxelSize / 2 < 0)
            indX--;
          if (point.y - vehicleY + planarVoxelSize / 2 < 0)
            indY--;

          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 &&
              indY < planarVoxelWidth) {
            float pointX1 = point.x - vehicleX;
            float pointY1 = point.y - vehicleY;
            float pointZ1 = point.z - vehicleZ;

            float dis1 = sqrt(pointX1 * pointX1 + pointY1 * pointY1);
            float angle1 = atan2(pointZ1 - minDyObsRelZ, dis1) * 180.0 / M_PI;
            if (angle1 > minDyObsAngle) {
              planarVoxelDyObs[planarVoxelWidth * indX + indY] = 0;
            }
          }
        }
      }

      if (useSorting) {
        for (int i = 0; i < kPlanarVoxelNum; i++) {
          int planarPointElevSize = planarPointElev[i].size();
          if (planarPointElevSize > 0) {
            sort(planarPointElev[i].begin(), planarPointElev[i].end());

            int quantileID = static_cast<int>(quantileZ * planarPointElevSize);
            if (quantileID < 0)
              quantileID = 0;
            else if (quantileID >= planarPointElevSize)
              quantileID = planarPointElevSize - 1;

            if (planarPointElev[i][quantileID] >
                    planarPointElev[i][0] + maxGroundLift &&
                limitGroundLift) {
              planarVoxelElev[i] = planarPointElev[i][0] + maxGroundLift;
            } else {
              planarVoxelElev[i] = planarPointElev[i][quantileID];
            }
          }
        }
      } else {
        for (int i = 0; i < kPlanarVoxelNum; i++) {
          int planarPointElevSize = planarPointElev[i].size();
          if (planarPointElevSize > 0) {
            float minZ = 1000.0;
            int minID = -1;
            for (int j = 0; j < planarPointElevSize; j++) {
              if (planarPointElev[i][j] < minZ) {
                minZ = planarPointElev[i][j];
                minID = j;
              }
            }

            if (minID != -1) {
              planarVoxelElev[i] = planarPointElev[i][minID];
            }
          }
        }
      }

      if (useLocalPlaneFit) {
        // Populate all candidates before fitting, so every cell sees its full neighborhood.
        for (int i = 0; i < kPlanarVoxelNum; ++i) {
          planarVoxelGroundValid[i] =
              !planarPointElev[i].empty() && std::isfinite(planarVoxelElev[i]);
        }
        for (int i = 0; i < kPlanarVoxelNum; ++i) {
          if (planarVoxelGroundValid[i]) {
            fitLocalGroundPlane(i);
          }
        }
      }

      terrainCloudElev->clear();
      int terrainCloudElevSize = 0;
      for (int i = 0; i < terrainCloudSize; i++) {
        point = terrainCloud->points[i];
        if (point.z - vehicleZ > minRelZ && point.z - vehicleZ < maxRelZ) {
          int indX =
              static_cast<int>((point.x - vehicleX + planarVoxelSize / 2) /
                               planarVoxelSize) +
              planarVoxelHalfWidth;
          int indY =
              static_cast<int>((point.y - vehicleY + planarVoxelSize / 2) /
                               planarVoxelSize) +
              planarVoxelHalfWidth;

          if (point.x - vehicleX + planarVoxelSize / 2 < 0)
            indX--;
          if (point.y - vehicleY + planarVoxelSize / 2 < 0)
            indY--;

          if (indX >= 0 && indX < planarVoxelWidth && indY >= 0 &&
              indY < planarVoxelWidth) {
            if (planarVoxelDyObs[planarVoxelWidth * indX + indY] <
                    minDyObsPointNum ||
                !clearDyObs) {
              const int planarIndex = planarVoxelWidth * indX + indY;
              float groundZ = planarVoxelElev[planarIndex];
              if (planarPlaneValid[planarIndex]) {
                const float localX = point.x - vehicleX;
                const float localY = point.y - vehicleY;
                groundZ = planarPlaneA[planarIndex] * localX +
                          planarPlaneB[planarIndex] * localY +
                          planarPlaneC[planarIndex];
              }
              float disZ = point.z - groundZ;
              if (considerDrop)
                disZ = fabs(disZ);
              int planarPointElevSize =
                  planarPointElev[planarVoxelWidth * indX + indY].size();
              if (disZ >= 0 && disZ < vehicleHeight &&
                  planarPointElevSize >= minBlockPointNum) {
                terrainCloudElev->push_back(point);
                terrainCloudElev->points[terrainCloudElevSize].intensity = disZ;

                terrainCloudElevSize++;
              }
            }
          }
        }
      }

      if (noDataObstacle && noDataInited == 2) {
        for (int i = 0; i < kPlanarVoxelNum; i++) {
          int planarPointElevSize = planarPointElev[i].size();
          if (planarPointElevSize < minBlockPointNum) {
            planarVoxelEdge[i] = 1;
          }
        }

        for (int noDataBlockSkipCount = 0;
             noDataBlockSkipCount < noDataBlockSkipNum;
             noDataBlockSkipCount++) {
          for (int i = 0; i < kPlanarVoxelNum; i++) {
            if (planarVoxelEdge[i] >= 1) {
              int indX = static_cast<int>(i / planarVoxelWidth);
              int indY = i % planarVoxelWidth;
              bool edgeVoxel = false;
              for (int dX = -1; dX <= 1; dX++) {
                for (int dY = -1; dY <= 1; dY++) {
                  if (indX + dX >= 0 && indX + dX < planarVoxelWidth &&
                      indY + dY >= 0 && indY + dY < planarVoxelWidth) {
                    if (planarVoxelEdge[planarVoxelWidth * (indX + dX) + indY +
                                        dY] < planarVoxelEdge[i]) {
                      edgeVoxel = true;
                    }
                  }
                }
              }

              if (!edgeVoxel)
                planarVoxelEdge[i]++;
            }
          }
        }

        for (int i = 0; i < kPlanarVoxelNum; i++) {
          if (planarVoxelEdge[i] > noDataBlockSkipNum) {
            int indX = static_cast<int>(i / planarVoxelWidth);
            int indY = i % planarVoxelWidth;

            point.x =
                planarVoxelSize * (indX - planarVoxelHalfWidth) + vehicleX;
            point.y =
                planarVoxelSize * (indY - planarVoxelHalfWidth) + vehicleY;
            point.z = vehicleZ;
            point.intensity = vehicleHeight;

            point.x -= planarVoxelSize / 4.0;
            point.y -= planarVoxelSize / 4.0;
            terrainCloudElev->push_back(point);

            point.x += planarVoxelSize / 2.0;
            terrainCloudElev->push_back(point);

            point.y += planarVoxelSize / 2.0;
            terrainCloudElev->push_back(point);

            point.x -= planarVoxelSize / 2.0;
            terrainCloudElev->push_back(point);
          }
        }
      }

      clearingCloud = false;

      // publish points with elevation
      sensor_msgs::msg::PointCloud2 terrainCloud2;
      pcl::toROSMsg(*terrainCloudElev, terrainCloud2);
      terrainCloud2.header.stamp = laserCloudStamp;
      terrainCloud2.header.frame_id = "odom";
      pubLaserCloud->publish(terrainCloud2);
    }

    rate.sleep();
  }

  return 0;
}

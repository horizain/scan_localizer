// Copyright 2026 horizain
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

#include <gtest/gtest.h>

#ifdef __unix__
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>
#include <string>

#include "scan_slam/common/control_ipc.hpp"
#include "scan_slam/common/sim_world.hpp"
#include "scan_slam/common/slocds_recorder.hpp"
#include "scan_slam/localizer/localizer_pipeline.hpp"
#include "scan_slam/mapper/mapper_pipeline.hpp"

namespace
{

std::string send_uds_line(const std::string & sock_path, const std::string & req)
{
#ifdef __unix__
  const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
  if (fd < 0) {return "";}
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  std::strncpy(addr.sun_path, sock_path.c_str(), sizeof(addr.sun_path) - 1u);
  if (::connect(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) < 0) {
    ::close(fd);
    return "";
  }
  const std::string wire = req + "\n";
  static_cast<void>(::send(fd, wire.data(), wire.size(), 0));
  std::string resp;
  char buf[1024];
  while (true) {
    const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
    if (n <= 0) {break;}
    resp.append(buf, static_cast<std::size_t>(n));
    if (resp.find('\n') != std::string::npos) {break;}
  }
  ::close(fd);
  return resp;
#else
  (void)sock_path;
  (void)req;
  return "";
#endif
}

TEST(ControlIpcTest, SlocdsRecorderWritesScanIntensityAndImuAsynchronously)
{
  const std::string out_path = "/tmp/test_slocds_recorder_out.slocds";
  std::filesystem::remove(out_path);

  sloc::SlocdsRecorder rec;
  std::string err;
  ASSERT_TRUE(rec.start(out_path, err)) << err;
  ASSERT_TRUE(rec.is_recording());

  sloc::Scan sc;
  for (int i = 0; i < 10; ++i) {
    const double ang = -1.0 + 0.2 * static_cast<double>(i);
    sc.points.emplace_back(2.0 * std::cos(ang), 2.0 * std::sin(ang));
    sc.intensities.push_back(20.0f + 5.0f * static_cast<float>(i));
  }
  rec.record_imu(1.005, 0.12);
  rec.record_scan(1.010, sloc::Pose2(0.5, 0.2, 0.1), sc);
  rec.stop();

  EXPECT_FALSE(rec.is_recording());
  EXPECT_EQ(rec.recorded_scans(), 1u);
  EXPECT_EQ(rec.dropped_records(), 0u);

  std::ifstream ifs(out_path);
  ASSERT_TRUE(ifs.is_open());
  std::stringstream ss;
  ss << ifs.rdbuf();
  const std::string content = ss.str();
  EXPECT_NE(content.find("IMU 1.005000 0.120000"), std::string::npos);
  EXPECT_NE(content.find("SCAN 1.010000"), std::string::npos);
  EXPECT_NE(content.find("INTENSITY 1.010000 10"), std::string::npos);
  std::filesystem::remove(out_path);
}

TEST(ControlIpcTest, SlocdsRecorderPreservesTrueAnglesAcrossMissingSectors)
{
  const std::string out_path = "/tmp/test_scan_slam_recorder_gap.slocds";
  std::filesystem::remove(out_path);

  sloc::SlocdsRecorder rec;
  std::string err;
  ASSERT_TRUE(rec.start(out_path, err)) << err;

  // 构造带 90 度大空洞（[-45°, +45°] 无回波）的扫描，验证录盘后不会把光束压缩进空洞
  sloc::Scan sc;
  constexpr double kStep = 0.02;  // ~1.15 deg
  for (int i = 0; i < 40; ++i) {
    const double a = -1.6 + static_cast<double>(i) * kStep;  // [-1.6, -0.82]
    sc.points.emplace_back(3.0 * std::cos(a), 3.0 * std::sin(a));
    sc.intensities.push_back(100.0f + static_cast<float>(i));
  }
  for (int i = 0; i < 40; ++i) {
    const double a = 0.8 + static_cast<double>(i) * kStep;  // [+0.8, +1.58]
    sc.points.emplace_back(4.0 * std::cos(a), 4.0 * std::sin(a));
    sc.intensities.push_back(200.0f + static_cast<float>(i));
  }
  rec.record_scan(2.500, sloc::Pose2(1.0, -0.5, 0.25), sc);
  rec.stop();

  std::ifstream ifs(out_path);
  ASSERT_TRUE(ifs.is_open());
  std::string line;
  bool parsed_scan = false;
  bool parsed_int = false;
  int n_bins = 0;
  double amin = 0.0, ainc = 0.0, rmax = 0.0;
  std::vector<double> ranges;
  std::vector<float> intens;
  while (std::getline(ifs, line)) {
    std::istringstream iss(line);
    std::string tag;
    iss >> tag;
    if (tag == "SCAN") {
      double st, ox, oy, oth;
      ASSERT_TRUE(static_cast<bool>(iss >> st >> ox >> oy >> oth >> amin >> ainc >> rmax >> n_bins));
      ranges.resize(static_cast<std::size_t>(n_bins));
      for (int i = 0; i < n_bins; ++i) {
        ASSERT_TRUE(static_cast<bool>(iss >> ranges[static_cast<std::size_t>(i)]));
      }
      parsed_scan = true;
    } else if (tag == "INTENSITY") {
      double st;
      int ni = 0;
      ASSERT_TRUE(static_cast<bool>(iss >> st >> ni));
      ASSERT_EQ(ni, n_bins);
      intens.resize(static_cast<std::size_t>(ni));
      for (int i = 0; i < ni; ++i) {
        ASSERT_TRUE(static_cast<bool>(iss >> intens[static_cast<std::size_t>(i)]));
      }
      parsed_int = true;
    }
  }
  ASSERT_TRUE(parsed_scan);
  ASSERT_TRUE(parsed_int);
  EXPECT_GT(n_bins, 140);  // 跨度 3.18 rad / 0.02 rad ≈ 160 槽（包含空洞槽）

  int valid_cnt = 0;
  for (int i = 0; i < n_bins; ++i) {
    const double a = amin + static_cast<double>(i) * ainc;
    const double r = ranges[static_cast<std::size_t>(i)];
    if (a > -0.75 && a < 0.75) {
      EXPECT_DOUBLE_EQ(r, 0.0) << "Gap sector must remain 0.0 at angle " << a;
    }
    if (r > 0.05) {
      ++valid_cnt;
      if (a < 0.0) {
        EXPECT_NEAR(r, 3.0, 1e-3);
        EXPECT_GE(intens[static_cast<std::size_t>(i)], 100.0f);
      } else {
        EXPECT_NEAR(r, 4.0, 1e-3);
        EXPECT_GE(intens[static_cast<std::size_t>(i)], 200.0f);
      }
    }
  }
  EXPECT_EQ(valid_cnt, 80);
  std::filesystem::remove(out_path);
}

TEST(ControlIpcTest, LocalizerAndMapperSidecarUdsControlPlaneEndToEnd)
{
  const auto wh = sloc::sim::make_warehouse(0.05);
  sloc::sim::ScanSimConfig scfg;
  scfg.beams = 180;
  scfg.range_max = 12.0;
  scfg.noise_std = 0.0;
  std::mt19937 rng(7);

  // 1) MapperPipeline 旁路 UDS 控制面：status / record / export_patch / save_map
  const std::string map_sock = "/tmp/test_scan_slam_mapper.sock";
  const std::string rec_path = "/tmp/test_mapper_ipc_rec.slocds";
  const std::string patch_base = "/tmp/test_mapper_ipc_patch";
  sloc::MapperPipelineConfig mcfg;
  mcfg.core.submap.resolution = 0.05;
  mcfg.core.enable_loop_closure = false;
  mcfg.control_socket_path = map_sock;
  sloc::MapperPipeline mpipe(mcfg);

  const std::string r_rec_on = send_uds_line(
    map_sock, std::string("{\"cmd\":\"record_start\",\"out\":\"") + rec_path + "\"}");
  EXPECT_NE(r_rec_on.find("\"ok\":true"), std::string::npos) << r_rec_on;

  for (int k = 0; k < 6; ++k) {
    const sloc::Pose2 pk(4.0 + 0.3 * k, 5.0, 0.0);
    mpipe.process_scan_with_odom(
      0.1 * k, sloc::sim::make_scan(wh, pk, scfg, rng),
      true, sloc::Pose2(0.3 * k, 0.0, 0.0));
  }

  const std::string r_rec_off = send_uds_line(map_sock, "{\"cmd\":\"record_stop\"}");
  EXPECT_NE(r_rec_off.find("\"ok\":true"), std::string::npos) << r_rec_off;

  const std::string r_mstatus = send_uds_line(map_sock, "{\"cmd\":\"status\"}");
  EXPECT_NE(r_mstatus.find("\"ok\":true"), std::string::npos) << r_mstatus;
  EXPECT_NE(r_mstatus.find("\"intensity_diag\""), std::string::npos) << r_mstatus;

  const std::string r_patch = send_uds_line(
    map_sock,
    std::string("{\"cmd\":\"export_patch\",\"min_x\":-1.0,\"max_x\":2.5,") +
    "\"min_y\":-2.0,\"max_y\":2.0,\"res\":0.02,\"margin\":0.5,\"out\":\"" +
    patch_base + "\"}");
  EXPECT_NE(r_patch.find("\"ok\":true"), std::string::npos) << r_patch;
  EXPECT_TRUE(std::filesystem::exists(patch_base + ".yaml"));

  // 2) LocalizerPipeline 旁路 UDS 控制面：status / set_param / register_patch / relocalize
  const std::string loc_sock = "/tmp/test_scan_slam_localizer.sock";
  sloc::PipelineConfig lcfg;
  lcfg.use_global_search = false;
  lcfg.control_socket_path = loc_sock;
  sloc::LocalizerPipeline lpipe(lcfg);
  ASSERT_TRUE(lpipe.load_map(wh, false));
  lpipe.set_initial_pose(sloc::Pose2(5.0, 5.0, 0.0));

  const std::string r_set = send_uds_line(
    loc_sock,
    "{\"cmd\":\"set_param\",\"jump_edge_thresh_m\":0.25,\"max_grazing_angle_deg\":78.0,"
    "\"scan_stack_frames\":4,\"use_intensity_frontend\":true,\"fine_mode\":true}");
  EXPECT_NE(r_set.find("\"ok\":true"), std::string::npos) << r_set;

  const std::string r_reg = send_uds_line(
    loc_sock,
    std::string("{\"cmd\":\"register_patch\",\"zone\":\"dock_1\",\"yaml\":\"") +
    patch_base + ".yaml\",\"sigma\":0.08}");
  EXPECT_NE(r_reg.find("\"ok\":true"), std::string::npos) << r_reg;

  const std::string r_lstatus = send_uds_line(loc_sock, "{\"cmd\":\"status\"}");
  EXPECT_NE(r_lstatus.find("\"ok\":true"), std::string::npos) << r_lstatus;
  EXPECT_NE(r_lstatus.find("\"fine_on\":true"), std::string::npos) << r_lstatus;

  const std::string r_clr = send_uds_line(loc_sock, "{\"cmd\":\"clear_patches\"}");
  EXPECT_NE(r_clr.find("\"ok\":true"), std::string::npos) << r_clr;

  // 触发一次定位错误并校验 UDS faults / blackbox_trigger / status 错误计数
  EXPECT_FALSE(lpipe.register_zone_patch_yaml("bad_zone", "/nonexistent/patch.yaml", 0.08));
  const std::string r_lfaults = send_uds_line(loc_sock, "{\"cmd\":\"faults\"}");
  EXPECT_NE(r_lfaults.find("\"ok\":true"), std::string::npos) << r_lfaults;
  EXPECT_NE(r_lfaults.find("LOC_ZONE_PATCH_FAILED"), std::string::npos) << r_lfaults;

  const std::string r_bb = send_uds_line(
    loc_sock, "{\"cmd\":\"blackbox_trigger\",\"detail\":\"manual_drill\"}");
  EXPECT_NE(r_bb.find("\"ok\":true"), std::string::npos) << r_bb;

  const std::string r_mfaults = send_uds_line(map_sock, "{\"cmd\":\"faults\"}");
  EXPECT_NE(r_mfaults.find("\"ok\":true"), std::string::npos) << r_mfaults;

  std::filesystem::remove(rec_path);
  std::filesystem::remove(patch_base + ".yaml");
  std::filesystem::remove(patch_base + ".pgm");
}


TEST(ControlIpcTest, SlocdsRecorderRotatesFilesOnByteLimitAndPreservesMeta)
{
  const std::string base = "/tmp/test_slocds_rot.slocds";
  std::filesystem::remove(base);
  std::filesystem::remove(base + ".1");
  std::filesystem::remove(base + ".2");

  sloc::SlocdsRecorder rec;
  std::string err;
  ASSERT_TRUE(rec.start(base, err, 256u, 2u)) << err;
  rec.record_meta("role", "mapper");
  for (int i = 0; i < 20; ++i) {
    rec.record_odom(1.0 + 0.1 * i, sloc::Pose2(0.1 * i, 0.0, 0.0), 0.5, 0.0, 0.0);
  }
  rec.stop();

  EXPECT_GE(rec.rotations(), 1u);
  EXPECT_TRUE(std::filesystem::exists(base));
  EXPECT_TRUE(std::filesystem::exists(base + ".1"));
  std::ifstream ifs(base);
  const std::string cur((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
  EXPECT_NE(cur.find("# META role=mapper"), std::string::npos);

  std::filesystem::remove(base);
  std::filesystem::remove(base + ".1");
  std::filesystem::remove(base + ".2");
}

}  // namespace

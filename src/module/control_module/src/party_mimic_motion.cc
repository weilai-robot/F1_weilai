#include "control_module/party_mimic_motion.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

#ifdef PARTY_MIMIC_HAS_ZLIB
#include <zlib.h>
#endif

namespace xyber_x1_infer::rl_control_module::party_mimic {

namespace {

constexpr double kPi = 3.14159265358979323846;

Mat3d MatMul(const Mat3d& A, const Mat3d& B) {
  Mat3d C{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      C[r * 3 + c] = A[r * 3 + 0] * B[0 * 3 + c] + A[r * 3 + 1] * B[1 * 3 + c] +
                     A[r * 3 + 2] * B[2 * 3 + c];
    }
  }
  return C;
}

Mat3d MatTranspose(const Mat3d& A) {
  return {A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]};
}

Vec3d MatVecMul(const Mat3d& A, const Vec3d& v) {
  return {A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2],
          A[6] * v[0] + A[7] * v[1] + A[8] * v[2]};
}

VecXd LerpVec(const VecXd& a, const VecXd& b, double s) {
  VecXd out(a.size());
  for (size_t i = 0; i < a.size(); ++i) {
    out[i] = (1.0 - s) * a[i] + s * b[i];
  }
  return out;
}

uint16_t ReadLE16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t ReadLE32(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}

struct ZipEntry {
  std::string name;
  uint16_t method = 0;
  uint32_t comp_size = 0;
  uint32_t uncomp_size = 0;
  uint32_t local_header_offset = 0;
};

std::vector<uint8_t> ReadFileBytes(const std::string& path) {
  std::ifstream ifs(path, std::ios::binary | std::ios::ate);
  if (!ifs) {
    throw std::runtime_error("PartyMimic: failed to open file: " + path);
  }
  const std::streamsize size = ifs.tellg();
  if (size <= 0) {
    throw std::runtime_error("PartyMimic: empty or unreadable file: " + path);
  }
  std::vector<uint8_t> buf(static_cast<size_t>(size));
  ifs.seekg(0, std::ios::beg);
  if (!ifs.read(reinterpret_cast<char*>(buf.data()), size)) {
    throw std::runtime_error("PartyMimic: failed reading file: " + path);
  }
  return buf;
}

std::unordered_map<std::string, std::vector<uint8_t>> ReadZipArchive(
    const std::vector<uint8_t>& buf, const std::string& path) {
  if (buf.size() < 22) {
    throw std::runtime_error("PartyMimic: invalid npz/zip (too small): " + path);
  }
  // Locate End of Central Directory (signature 0x06054b50)
  const size_t min_eocd = buf.size() > 65557 ? buf.size() - 65557 : 0;
  size_t eocd_pos = std::string::npos;
  for (size_t i = buf.size() - 22;; --i) {
    if (ReadLE32(buf.data() + i) == 0x06054b50U) {
      eocd_pos = i;
      break;
    }
    if (i == min_eocd) break;
  }
  if (eocd_pos == std::string::npos) {
    throw std::runtime_error("PartyMimic: invalid npz/zip (EOCD not found): " + path);
  }

  const uint16_t num_entries = ReadLE16(buf.data() + eocd_pos + 10);
  const uint32_t cd_size = ReadLE32(buf.data() + eocd_pos + 12);
  const uint32_t cd_offset = ReadLE32(buf.data() + eocd_pos + 16);
  if (static_cast<size_t>(cd_offset) + static_cast<size_t>(cd_size) > buf.size()) {
    throw std::runtime_error("PartyMimic: corrupt npz central directory: " + path);
  }

  std::vector<ZipEntry> entries;
  entries.reserve(num_entries);
  size_t pos = cd_offset;
  for (uint16_t e = 0; e < num_entries; ++e) {
    if (pos + 46 > buf.size() || ReadLE32(buf.data() + pos) != 0x02014b50U) {
      throw std::runtime_error("PartyMimic: corrupt npz central directory entry: " + path);
    }
    ZipEntry ze;
    ze.method = ReadLE16(buf.data() + pos + 10);
    ze.comp_size = ReadLE32(buf.data() + pos + 20);
    ze.uncomp_size = ReadLE32(buf.data() + pos + 24);
    const uint16_t name_len = ReadLE16(buf.data() + pos + 28);
    const uint16_t extra_len = ReadLE16(buf.data() + pos + 30);
    const uint16_t comment_len = ReadLE16(buf.data() + pos + 32);
    ze.local_header_offset = ReadLE32(buf.data() + pos + 42);
    if (pos + 46 + name_len + extra_len + comment_len > buf.size()) {
      throw std::runtime_error("PartyMimic: truncated npz central directory entry: " + path);
    }
    ze.name.assign(reinterpret_cast<const char*>(buf.data() + pos + 46), name_len);
    entries.push_back(std::move(ze));
    pos += 46 + name_len + extra_len + comment_len;
  }

  std::unordered_map<std::string, std::vector<uint8_t>> files;
  for (const auto& ze : entries) {
    const size_t lh = ze.local_header_offset;
    if (lh + 30 > buf.size() || ReadLE32(buf.data() + lh) != 0x04034b50U) {
      throw std::runtime_error("PartyMimic: corrupt npz local header for " + ze.name);
    }
    const uint16_t lh_name_len = ReadLE16(buf.data() + lh + 26);
    const uint16_t lh_extra_len = ReadLE16(buf.data() + lh + 28);
    const size_t data_off = lh + 30 + lh_name_len + lh_extra_len;
    if (data_off + ze.comp_size > buf.size()) {
      throw std::runtime_error("PartyMimic: truncated npz entry payload for " + ze.name);
    }

    if (ze.method == 0) {
      // ZIP_STORED (uncompressed, default of numpy.savez)
      files[ze.name] = std::vector<uint8_t>(
          buf.begin() + static_cast<std::ptrdiff_t>(data_off),
          buf.begin() + static_cast<std::ptrdiff_t>(data_off + ze.uncomp_size));
    } else if (ze.method == 8) {
#ifdef PARTY_MIMIC_HAS_ZLIB
      std::vector<uint8_t> out(ze.uncomp_size);
      z_stream zs{};
      zs.next_in = const_cast<Bytef*>(reinterpret_cast<const Bytef*>(buf.data() + data_off));
      zs.avail_in = ze.comp_size;
      zs.next_out = reinterpret_cast<Bytef*>(out.data());
      zs.avail_out = ze.uncomp_size;
      if (inflateInit2(&zs, -MAX_WBITS) != Z_OK) {
        throw std::runtime_error("PartyMimic: zlib inflateInit2 failed for " + ze.name);
      }
      const int rc = inflate(&zs, Z_FINISH);
      inflateEnd(&zs);
      if (rc != Z_STREAM_END || zs.total_out != ze.uncomp_size) {
        throw std::runtime_error("PartyMimic: zlib inflate failed for " + ze.name);
      }
      files[ze.name] = std::move(out);
#else
      throw std::runtime_error(
          "PartyMimic: compressed .npz entry (" + ze.name +
          ") requires zlib; re-save with numpy.savez (uncompressed) or compile with ZLIB");
#endif
    } else {
      throw std::runtime_error("PartyMimic: unsupported zip method " + std::to_string(ze.method) +
                               " in " + ze.name);
    }
  }
  return files;
}

struct NpyArray {
  std::string descr;
  bool fortran_order = false;
  std::vector<size_t> shape;
  const uint8_t* data = nullptr;
  size_t data_bytes = 0;

  size_t NumElements() const {
    size_t n = 1;
    for (size_t d : shape) n *= d;
    return n;
  }
};

NpyArray ParseNpy(const std::vector<uint8_t>& raw, const std::string& name) {
  if (raw.size() < 10 || raw[0] != 0x93 || raw[1] != 'N' || raw[2] != 'U' || raw[3] != 'M' ||
      raw[4] != 'P' || raw[5] != 'Y') {
    throw std::runtime_error("PartyMimic: invalid .npy magic for " + name);
  }
  const uint8_t major = raw[6];
  size_t header_len = 0;
  size_t header_off = 0;
  if (major == 1) {
    header_len = ReadLE16(raw.data() + 8);
    header_off = 10;
  } else if (major == 2 || major == 3) {
    if (raw.size() < 12) {
      throw std::runtime_error("PartyMimic: truncated .npy v2/v3 header for " + name);
    }
    header_len = ReadLE32(raw.data() + 8);
    header_off = 12;
  } else {
    throw std::runtime_error("PartyMimic: unsupported .npy version for " + name);
  }
  if (header_off + header_len > raw.size()) {
    throw std::runtime_error("PartyMimic: truncated .npy header body for " + name);
  }

  const std::string header(reinterpret_cast<const char*>(raw.data() + header_off), header_len);
  NpyArray arr;

  auto descr_pos = header.find("'descr'");
  if (descr_pos == std::string::npos) descr_pos = header.find("\"descr\"");
  if (descr_pos == std::string::npos) {
    throw std::runtime_error("PartyMimic: missing descr in .npy " + name);
  }
  const auto colon_d = header.find(':', descr_pos);
  const auto q1 = header.find_first_of("'\"", colon_d + 1);
  const auto q2 = header.find(header[q1], q1 + 1);
  if (colon_d == std::string::npos || q1 == std::string::npos || q2 == std::string::npos) {
    throw std::runtime_error("PartyMimic: malformed descr in .npy " + name);
  }
  arr.descr = header.substr(q1 + 1, q2 - q1 - 1);

  auto fo_pos = header.find("fortran_order");
  if (fo_pos != std::string::npos) {
    const auto colon_f = header.find(':', fo_pos);
    const auto true_pos = header.find("True", colon_f);
    const auto comma_pos = header.find(',', colon_f);
    if (true_pos != std::string::npos && (comma_pos == std::string::npos || true_pos < comma_pos)) {
      arr.fortran_order = true;
    }
  }

  auto sh_pos = header.find("shape");
  if (sh_pos == std::string::npos) {
    throw std::runtime_error("PartyMimic: missing shape in .npy " + name);
  }
  const auto lp = header.find('(', sh_pos);
  const auto rp = header.find(')', lp);
  if (lp == std::string::npos || rp == std::string::npos) {
    throw std::runtime_error("PartyMimic: malformed shape in .npy " + name);
  }
  std::string shape_str = header.substr(lp + 1, rp - lp - 1);
  std::stringstream ss(shape_str);
  std::string token;
  while (std::getline(ss, token, ',')) {
    const auto first = token.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) continue;
    const auto last = token.find_last_not_of(" \t\r\n");
    arr.shape.push_back(static_cast<size_t>(std::stoull(token.substr(first, last - first + 1))));
  }

  arr.data = raw.data() + header_off + header_len;
  arr.data_bytes = raw.size() - (header_off + header_len);
  return arr;
}

std::vector<double> ReadNumericAsDouble(const NpyArray& arr, const std::string& name) {
  if (arr.fortran_order && arr.shape.size() > 1) {
    throw std::runtime_error("PartyMimic: Fortran-order array unsupported for " + name);
  }
  const size_t n = arr.NumElements();
  std::vector<double> out(n);
  if (arr.descr == "<f4" || arr.descr == "f4") {
    if (arr.data_bytes < n * sizeof(float)) {
      throw std::runtime_error("PartyMimic: payload too small for float32 " + name);
    }
    for (size_t i = 0; i < n; ++i) {
      float v = 0.0f;
      std::memcpy(&v, arr.data + i * sizeof(float), sizeof(float));
      out[i] = static_cast<double>(v);
    }
  } else if (arr.descr == "<f8" || arr.descr == "f8") {
    if (arr.data_bytes < n * sizeof(double)) {
      throw std::runtime_error("PartyMimic: payload too small for float64 " + name);
    }
    for (size_t i = 0; i < n; ++i) {
      double v = 0.0;
      std::memcpy(&v, arr.data + i * sizeof(double), sizeof(double));
      out[i] = v;
    }
  } else if (arr.descr == "<i4" || arr.descr == "i4") {
    if (arr.data_bytes < n * sizeof(int32_t)) {
      throw std::runtime_error("PartyMimic: payload too small for int32 " + name);
    }
    for (size_t i = 0; i < n; ++i) {
      int32_t v = 0;
      std::memcpy(&v, arr.data + i * sizeof(int32_t), sizeof(int32_t));
      out[i] = static_cast<double>(v);
    }
  } else if (arr.descr == "<i8" || arr.descr == "i8") {
    if (arr.data_bytes < n * sizeof(int64_t)) {
      throw std::runtime_error("PartyMimic: payload too small for int64 " + name);
    }
    for (size_t i = 0; i < n; ++i) {
      int64_t v = 0;
      std::memcpy(&v, arr.data + i * sizeof(int64_t), sizeof(int64_t));
      out[i] = static_cast<double>(v);
    }
  } else {
    throw std::runtime_error("PartyMimic: unsupported numeric dtype '" + arr.descr + "' for " +
                             name);
  }
  return out;
}

std::vector<std::string> ReadStringArray(const NpyArray& arr, const std::string& name) {
  const size_t n = arr.NumElements();
  std::vector<std::string> out;
  out.reserve(n);
  if (arr.descr.size() >= 3 && (arr.descr[0] == '<' || arr.descr[0] == '|') &&
      arr.descr[1] == 'U') {
    const size_t chars = static_cast<size_t>(std::stoull(arr.descr.substr(2)));
    const size_t stride = chars * 4;
    if (arr.data_bytes < n * stride) {
      throw std::runtime_error("PartyMimic: payload too small for unicode array " + name);
    }
    for (size_t i = 0; i < n; ++i) {
      std::string s;
      for (size_t c = 0; c < chars; ++c) {
        const uint32_t cp = ReadLE32(arr.data + i * stride + c * 4);
        if (cp == 0) break;
        if (cp < 128) s.push_back(static_cast<char>(cp));
      }
      out.push_back(std::move(s));
    }
  } else if (arr.descr.size() >= 3 && (arr.descr[0] == '|' || arr.descr[0] == '<') &&
             arr.descr[1] == 'S') {
    const size_t chars = static_cast<size_t>(std::stoull(arr.descr.substr(2)));
    if (arr.data_bytes < n * chars) {
      throw std::runtime_error("PartyMimic: payload too small for byte string array " + name);
    }
    for (size_t i = 0; i < n; ++i) {
      const char* base = reinterpret_cast<const char*>(arr.data + i * chars);
      size_t len = 0;
      while (len < chars && base[len] != '\0') ++len;
      out.emplace_back(base, len);
    }
  } else {
    throw std::runtime_error("PartyMimic: unsupported string dtype '" + arr.descr + "' for " +
                             name);
  }
  return out;
}

}  // namespace

// ---- Rotation utilities ----

Vec4d QuatNormalize(const Vec4d& q) {
  const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (!std::isfinite(n) || n < 1e-12) {
    return {1.0, 0.0, 0.0, 0.0};
  }
  return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

Vec4d QuatMul(const Vec4d& a, const Vec4d& b) {
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
          a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
          a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

Vec4d QuatExp(const Vec3d& rot_vec_rad) {
  const double theta = std::sqrt(rot_vec_rad[0] * rot_vec_rad[0] +
                                 rot_vec_rad[1] * rot_vec_rad[1] +
                                 rot_vec_rad[2] * rot_vec_rad[2]);
  if (!std::isfinite(theta) || theta < 1e-12) {
    return {1.0, 0.0, 0.0, 0.0};
  }
  const double half = 0.5 * theta;
  const double s = (theta < 1e-5) ? (0.5 - theta * theta / 48.0) : (std::sin(half) / theta);
  return QuatNormalize({std::cos(half), rot_vec_rad[0] * s, rot_vec_rad[1] * s,
                        rot_vec_rad[2] * s});
}

Mat3d QuatToMat(const Vec4d& q_in) {
  const Vec4d q = QuatNormalize(q_in);
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  return {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z),       2.0 * (x * z + w * y),
          2.0 * (x * y + w * z),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
          2.0 * (x * z - w * y),       2.0 * (y * z + w * x),       1.0 - 2.0 * (x * x + y * y)};
}

Vec4d MatToQuat(const Mat3d& R) {
  const double tr = R[0] + R[4] + R[8];
  Vec4d q{};
  if (tr > 0.0) {
    const double s = 2.0 * std::sqrt(tr + 1.0);
    q = {0.25 * s, (R[7] - R[5]) / s, (R[2] - R[6]) / s, (R[3] - R[1]) / s};
  } else if (R[0] > R[4] && R[0] > R[8]) {
    const double s = 2.0 * std::sqrt(1.0 + R[0] - R[4] - R[8]);
    q = {(R[7] - R[5]) / s, 0.25 * s, (R[1] + R[3]) / s, (R[2] + R[6]) / s};
  } else if (R[4] > R[8]) {
    const double s = 2.0 * std::sqrt(1.0 + R[4] - R[0] - R[8]);
    q = {(R[2] - R[6]) / s, (R[1] + R[3]) / s, 0.25 * s, (R[5] + R[7]) / s};
  } else {
    const double s = 2.0 * std::sqrt(1.0 + R[8] - R[0] - R[4]);
    q = {(R[3] - R[1]) / s, (R[2] + R[6]) / s, (R[5] + R[7]) / s, 0.25 * s};
  }
  q = QuatNormalize(q);
  if (q[0] < 0.0) {
    q = {-q[0], -q[1], -q[2], -q[3]};
  }
  return q;
}

double YawFromQuat(const Vec4d& q_wxyz) {
  const Mat3d R = QuatToMat(q_wxyz);
  return std::atan2(R[3], R[0]);
}

Vec4d YawQuat(double yaw_rad) {
  return {std::cos(0.5 * yaw_rad), 0.0, 0.0, std::sin(0.5 * yaw_rad)};
}

Vec4d QuatSlerp(const Vec4d& q0_in, const Vec4d& q1_in, double t) {
  Vec4d q0 = QuatNormalize(q0_in);
  Vec4d q1 = QuatNormalize(q1_in);
  double dot = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
  if (dot < 0.0) {
    q1 = {-q1[0], -q1[1], -q1[2], -q1[3]};
    dot = -dot;
  }
  dot = std::clamp(dot, 0.0, 1.0);
  const double theta = std::acos(dot);
  const double sin_theta = std::sin(theta);
  double w0 = 1.0 - t;
  double w1 = t;
  if (sin_theta > 1e-6) {
    w0 = std::sin((1.0 - t) * theta) / sin_theta;
    w1 = std::sin(t * theta) / sin_theta;
  }
  return QuatNormalize({w0 * q0[0] + w1 * q1[0], w0 * q0[1] + w1 * q1[1],
                        w0 * q0[2] + w1 * q1[2], w0 * q0[3] + w1 * q1[3]});
}

double TiltAngleFromQuat(const Vec4d& q_wxyz) {
  const Mat3d R = QuatToMat(q_wxyz);
  return std::acos(std::clamp(R[8], -1.0, 1.0));
}

Vec3d QuatToRpyDeg(const Vec4d& q_wxyz) {
  constexpr double kRad2Deg = 180.0 / kPi;
  const Mat3d R = QuatToMat(q_wxyz);
  const double roll = std::atan2(R[7], R[8]);
  const double pitch = std::asin(std::clamp(-R[6], -1.0, 1.0));
  const double yaw = std::atan2(R[3], R[0]);
  return {roll * kRad2Deg, pitch * kRad2Deg, yaw * kRad2Deg};
}

Vec4d RpyDegToQuat(const Vec3d& rpy_deg) {
  constexpr double kDeg2Rad = kPi / 180.0;
  const double r = rpy_deg[0] * kDeg2Rad;
  const double p = rpy_deg[1] * kDeg2Rad;
  const double y = rpy_deg[2] * kDeg2Rad;
  const double cr = std::cos(r), sr = std::sin(r);
  const double cp = std::cos(p), sp = std::sin(p);
  const double cy = std::cos(y), sy = std::sin(y);
  const Mat3d Rz{cy, -sy, 0.0, sy, cy, 0.0, 0.0, 0.0, 1.0};
  const Mat3d Ry{cp, 0.0, sp, 0.0, 1.0, 0.0, -sp, 0.0, cp};
  const Mat3d Rx{1.0, 0.0, 0.0, 0.0, cr, -sr, 0.0, sr, cr};
  return MatToQuat(MatMul(MatMul(Rz, Ry), Rx));
}

Vec3d RelativeQuatRpyDeg(const Vec4d& q_robot_wxyz, const Vec4d& q_ref_wxyz) {
  const Mat3d R_robot = QuatToMat(q_robot_wxyz);
  const Mat3d R_ref = QuatToMat(q_ref_wxyz);
  const Mat3d R_rel = MatMul(MatTranspose(R_robot), R_ref);
  return QuatToRpyDeg(MatToQuat(R_rel));
}

Vec3d ProjectedGravityFromQuat(const Vec4d& q_wxyz) {
  const Mat3d R = QuatToMat(q_wxyz);
  return {-R[6], -R[7], -R[8]};
}

Vec3d RotateVecByQuat(const Vec4d& q_wxyz, const Vec3d& v) {
  return MatVecMul(QuatToMat(q_wxyz), v);
}

Vec4d ComputeWorldLevelQuat(const Vec3d& gravity_up_world, double* tilt_rad_out) {
  const double norm = std::sqrt(gravity_up_world[0] * gravity_up_world[0] +
                                gravity_up_world[1] * gravity_up_world[1] +
                                gravity_up_world[2] * gravity_up_world[2]);
  if (!std::isfinite(norm) || norm < 1e-6) {
    if (tilt_rad_out != nullptr) *tilt_rad_out = 0.0;
    return {1.0, 0.0, 0.0, 0.0};
  }
  const Vec3d u{gravity_up_world[0] / norm, gravity_up_world[1] / norm, gravity_up_world[2] / norm};
  const double cos_t = std::clamp(u[2], -1.0, 1.0);
  if (tilt_rad_out != nullptr) {
    *tilt_rad_out = std::acos(cos_t);
  }
  if (cos_t > -0.999999) {
    // Half-angle exact quaternion rotating unit u -> (0, 0, 1):
    //   u . e_z = u_z,  u x e_z = (u_y, -u_x, 0)
    return QuatNormalize({1.0 + cos_t, u[1], -u[0], 0.0});
  }
  return {0.0, 1.0, 0.0, 0.0};
}

void CompensateTorsoImuToPelvis(const Vec4d& q_w_torso_wxyz, const Vec3d& w_torso_in_torso,
                                double q_lumbar_yaw, double q_lumbar_roll, double q_lumbar_pitch,
                                double dq_lumbar_yaw, double dq_lumbar_roll, double dq_lumbar_pitch,
                                Vec4d& q_w_pelvis_wxyz, Vec3d& w_pelvis_in_pelvis,
                                bool compensate_gyro) {
  // F1 lumbar kinematic chain (verified against assets/f1/f1_party.xml & lumbar_kinematics.cc):
  //   lumbar_yaw   : +Z
  //   lumbar_roll  : -X (positive = tilt left)
  //   lumbar_pitch : +Y (positive = pitch forward)
  //   R_base_to_torso = R_z(q_yaw) * R_x(-q_roll) * R_y(+q_pitch)
  const double cz = std::cos(q_lumbar_yaw), sz = std::sin(q_lumbar_yaw);
  const double cx = std::cos(-q_lumbar_roll), sx = std::sin(-q_lumbar_roll);
  const double cy = std::cos(q_lumbar_pitch), sy = std::sin(q_lumbar_pitch);

  const Mat3d Rz{cz, -sz, 0.0, sz, cz, 0.0, 0.0, 0.0, 1.0};
  const Mat3d Rx{1.0, 0.0, 0.0, 0.0, cx, -sx, 0.0, sx, cx};
  const Mat3d Ry{cy, 0.0, sy, 0.0, 1.0, 0.0, -sy, 0.0, cy};

  const Mat3d RzRx = MatMul(Rz, Rx);
  const Mat3d R_bt = MatMul(RzRx, Ry);

  const Mat3d R_w_torso = QuatToMat(q_w_torso_wxyz);
  const Mat3d R_w_base = MatMul(R_w_torso, MatTranspose(R_bt));
  q_w_pelvis_wxyz = MatToQuat(R_w_base);

  const Vec3d w_torso_in_base = MatVecMul(R_bt, w_torso_in_torso);
  if (compensate_gyro) {
    const Vec3d w_roll = MatVecMul(Rz, {-dq_lumbar_roll, 0.0, 0.0});
    const Vec3d w_pitch = MatVecMul(RzRx, {0.0, dq_lumbar_pitch, 0.0});
    const Vec3d w_rel_base{w_roll[0] + w_pitch[0], w_roll[1] + w_pitch[1],
                           dq_lumbar_yaw + w_roll[2] + w_pitch[2]};
    w_pelvis_in_pelvis = {w_torso_in_base[0] - w_rel_base[0], w_torso_in_base[1] - w_rel_base[1],
                          w_torso_in_base[2] - w_rel_base[2]};
  } else {
    w_pelvis_in_pelvis = w_torso_in_base;
  }
}

bool ApplyAnkleDiamondGuard(double q_pitch, double q_roll, double dq_pitch, double dq_roll,
                            double roll_coef, double lo_soft, double hi_soft, double lo_hard,
                            double hi_hard, double k_wall, double d_wall, double& tau_pitch,
                            double& tau_roll) {
  const double k = std::abs(roll_coef);
  const double n2 = 1.0 + k * k;
  const double hi_span = std::max(1e-4, hi_hard - hi_soft);
  const double lo_span = std::max(1e-4, lo_soft - lo_hard);
  bool active = false;

  for (const double s : {+k, -k}) {
    const double c = q_pitch + s * q_roll;
    const double dc = dq_pitch + s * dq_roll;
    if (c > hi_soft) {
      active = true;
      const double pen = c - hi_soft;
      const double u = std::clamp(pen / hi_span, 0.0, 1.0);
      const double tau_n = tau_pitch + s * tau_roll;
      if (tau_n > 0.0) {
        const double cut = u * (tau_n / n2);
        tau_pitch -= cut;
        tau_roll -= cut * s;
      }
      const double f_wall = k_wall * pen + d_wall * std::max(0.0, dc);
      tau_pitch -= f_wall / n2;
      tau_roll -= (f_wall * s) / n2;
    } else if (c < lo_soft) {
      active = true;
      const double pen = lo_soft - c;
      const double u = std::clamp(pen / lo_span, 0.0, 1.0);
      const double tau_n = tau_pitch + s * tau_roll;
      if (tau_n < 0.0) {
        const double cut = u * (tau_n / n2);
        tau_pitch -= cut;
        tau_roll -= cut * s;
      }
      const double f_wall = k_wall * pen + d_wall * std::max(0.0, -dc);
      tau_pitch += f_wall / n2;
      tau_roll += (f_wall * s) / n2;
    }
  }
  return active;
}

// ---- Motion loader ----

MotionClip LoadMotionNpz(const std::string& npz_path,
                         const std::vector<std::string>& expected_joint_names) {
  const auto bytes = ReadFileBytes(npz_path);
  const auto files = ReadZipArchive(bytes, npz_path);

  auto require_entry = [&](const std::string& key) -> const std::vector<uint8_t>& {
    const auto it = files.find(key);
    if (it == files.end()) {
      throw std::runtime_error("PartyMimic: missing '" + key + "' in " + npz_path);
    }
    return it->second;
  };

  const NpyArray fps_arr = ParseNpy(require_entry("fps.npy"), "fps.npy");
  const auto fps_vals = ReadNumericAsDouble(fps_arr, "fps.npy");
  if (fps_vals.empty() || !std::isfinite(fps_vals[0]) || std::abs(fps_vals[0] - 50.0) > 1e-3) {
    throw std::runtime_error("PartyMimic: motion fps must be 50 Hz (got " +
                             (fps_vals.empty() ? std::string("empty") : std::to_string(fps_vals[0])) +
                             ") in " + npz_path);
  }

  const NpyArray jp_arr = ParseNpy(require_entry("joint_pos.npy"), "joint_pos.npy");
  const NpyArray bp_arr = ParseNpy(require_entry("body_pos_w.npy"), "body_pos_w.npy");
  const NpyArray bq_arr = ParseNpy(require_entry("body_quat_w.npy"), "body_quat_w.npy");

  if (jp_arr.shape.size() != 2) {
    throw std::runtime_error("PartyMimic: joint_pos must be 2-D (T, J) in " + npz_path);
  }
  const size_t T = jp_arr.shape[0];
  const size_t J_file = jp_arr.shape[1];
  if (T < 2 || J_file == 0) {
    throw std::runtime_error("PartyMimic: invalid joint_pos dimensions in " + npz_path);
  }
  if (bp_arr.shape.size() != 3 || bp_arr.shape[0] != T || bp_arr.shape[1] < 1 ||
      bp_arr.shape[2] != 3) {
    throw std::runtime_error("PartyMimic: body_pos_w must be (T, >=1, 3) in " + npz_path);
  }
  if (bq_arr.shape.size() != 3 || bq_arr.shape[0] != T || bq_arr.shape[1] < 1 ||
      bq_arr.shape[2] != 4) {
    throw std::runtime_error("PartyMimic: body_quat_w must be (T, >=1, 4) in " + npz_path);
  }

  const auto jp_vals = ReadNumericAsDouble(jp_arr, "joint_pos.npy");
  const auto bp_vals = ReadNumericAsDouble(bp_arr, "body_pos_w.npy");
  const auto bq_vals = ReadNumericAsDouble(bq_arr, "body_quat_w.npy");

  MotionClip clip;
  clip.fps = fps_vals[0];
  clip.num_frames = static_cast<int>(T);

  // Optional joint_names check & automatic column remap
  std::vector<size_t> col_map;
  const auto jn_it = files.find("joint_names.npy");
  if (jn_it != files.end()) {
    const NpyArray jn_arr = ParseNpy(jn_it->second, "joint_names.npy");
    clip.joint_names = ReadStringArray(jn_arr, "joint_names.npy");
    if (clip.joint_names.size() != J_file) {
      throw std::runtime_error("PartyMimic: joint_names length != joint_pos cols in " + npz_path);
    }
  }

  if (!expected_joint_names.empty()) {
    if (!clip.joint_names.empty()) {
      std::unordered_map<std::string, size_t> name_to_col;
      for (size_t c = 0; c < clip.joint_names.size(); ++c) {
        name_to_col[clip.joint_names[c]] = c;
      }
      col_map.reserve(expected_joint_names.size());
      for (const auto& jname : expected_joint_names) {
        const auto it = name_to_col.find(jname);
        if (it == name_to_col.end()) {
          throw std::runtime_error("PartyMimic: joint '" + jname + "' not found in motion npz " +
                                   npz_path);
        }
        col_map.push_back(it->second);
      }
      clip.joint_names = expected_joint_names;
    } else {
      if (J_file != expected_joint_names.size()) {
        throw std::runtime_error("PartyMimic: motion joint count (" + std::to_string(J_file) +
                                 ") != controller joint_list size (" +
                                 std::to_string(expected_joint_names.size()) + ")");
      }
      col_map.resize(J_file);
      for (size_t c = 0; c < J_file; ++c) col_map[c] = c;
    }
  } else {
    col_map.resize(J_file);
    for (size_t c = 0; c < J_file; ++c) col_map[c] = c;
  }

  clip.num_joints = static_cast<int>(col_map.size());
  clip.joint_pos.resize(T);
  clip.root_pos.resize(T);
  clip.root_quat.resize(T);

  const size_t B_pos = bp_arr.shape[1];
  const size_t B_quat = bq_arr.shape[1];
  for (size_t t = 0; t < T; ++t) {
    VecXd q(static_cast<size_t>(clip.num_joints));
    for (int j = 0; j < clip.num_joints; ++j) {
      q[static_cast<size_t>(j)] = jp_vals[t * J_file + col_map[static_cast<size_t>(j)]];
    }
    clip.joint_pos[t] = std::move(q);

    const size_t bp_base = t * B_pos * 3;
    clip.root_pos[t] = {bp_vals[bp_base], bp_vals[bp_base + 1], bp_vals[bp_base + 2]};

    const size_t bq_base = t * B_quat * 4;
    clip.root_quat[t] = QuatNormalize({bq_vals[bq_base], bq_vals[bq_base + 1],
                                       bq_vals[bq_base + 2], bq_vals[bq_base + 3]});
  }
  return clip;
}

// ---- PartyMimicRuntime ----

PartyMimicRuntime::ResetSummary PartyMimicRuntime::Reset(
    const MotionClip& raw_clip, const VecXd& default_joint_pos, int history_steps, int goal_frames,
    const AlignConfig& align_cfg, const VecXd& q_cur, const VecXd& qd_cur, const Vec3d& w_b_cur,
    const Vec4d& q_imu_pelvis_wxyz, const VecXd& return_stand_pos) {
  if (raw_clip.num_frames < 2) {
    throw std::runtime_error("PartyMimicRuntime::Reset: motion clip has fewer than 2 frames");
  }
  J_ = static_cast<int>(default_joint_pos.size());
  if (raw_clip.num_joints != J_ || static_cast<int>(q_cur.size()) != J_ ||
      static_cast<int>(qd_cur.size()) != J_ || static_cast<int>(return_stand_pos.size()) != J_) {
    throw std::runtime_error("PartyMimicRuntime::Reset: joint dimension mismatch");
  }
  H_ = history_steps;
  K_ = goal_frames;
  P_ = 3 * J_ + 6;
  q0_ = default_joint_pos;
  streaming_mode_ = false;
  stream_step_count_ = 0;

  // 1. Heading (yaw) alignment: define motion frame at start-up so robot heading matches ref[0].
  //    Using a pure Z-axis rotation leaves projected gravity -R[2,:] physically unchanged!
  const Vec4d q_imu0 = QuatNormalize(q_imu_pelvis_wxyz);
  double delta_yaw = 0.0;
  if (align_cfg.align_yaw) {
    delta_yaw = YawFromQuat(raw_clip.root_quat[0]) - YawFromQuat(q_imu0);
    delta_yaw = std::atan2(std::sin(delta_yaw), std::cos(delta_yaw));
  }
  delta_yaw_rad_ = delta_yaw;
  q_yaw_align_ = YawQuat(delta_yaw);
  const Vec4d q_robot_motion_0 = QuatNormalize(QuatMul(q_yaw_align_, q_imu0));

  // 2. Build effective reference trajectory:
  //    [lead-in from current pose -> ref[0]] + [optional hold ref[0]] + [raw clip] +
  //    [optional return-to-stand] + [tail static padding]
  const int n_lead = std::max(0, align_cfg.lead_in_frames);
  const int n_hold0 = std::max(0, align_cfg.hold_first_frames);
  const int n_ret = std::max(0, align_cfg.return_to_stand_frames);
  const int n_tail = std::max(0, align_cfg.tail_hold_frames);

  eff_jq_.clear();
  eff_rp_.clear();
  eff_rq_.clear();
  const size_t total_reserve =
      static_cast<size_t>(n_lead + n_hold0 + raw_clip.num_frames + n_ret + n_tail);
  eff_jq_.reserve(total_reserve);
  eff_rp_.reserve(total_reserve);
  eff_rq_.reserve(total_reserve);

  // 2a. Policy-driven reference lead-in (cosine ease-in-out):
  //     At effective frame 0: eff_jq_[0] == q_cur and eff_rq_[0] == q_robot_motion_0,
  //     so initial relative orientation R_robot^T R_ref == I and initial pose error == 0.
  for (int k = 0; k < n_lead; ++k) {
    const double frac = static_cast<double>(k) / static_cast<double>(n_lead);
    const double s = 0.5 * (1.0 - std::cos(kPi * frac));
    eff_jq_.push_back(LerpVec(q_cur, raw_clip.joint_pos[0], s));
    eff_rp_.push_back(raw_clip.root_pos[0]);
    eff_rq_.push_back(QuatSlerp(q_robot_motion_0, raw_clip.root_quat[0], s));
  }

  // 2b. Optional hold on raw frame 0
  for (int k = 0; k < n_hold0; ++k) {
    eff_jq_.push_back(raw_clip.joint_pos[0]);
    eff_rp_.push_back(raw_clip.root_pos[0]);
    eff_rq_.push_back(raw_clip.root_quat[0]);
  }

  clip_start_frame_ = static_cast<int>(eff_jq_.size());

  // 2c. Raw reference clip
  for (int f = 0; f < raw_clip.num_frames; ++f) {
    eff_jq_.push_back(raw_clip.joint_pos[static_cast<size_t>(f)]);
    eff_rp_.push_back(raw_clip.root_pos[static_cast<size_t>(f)]);
    eff_rq_.push_back(raw_clip.root_quat[static_cast<size_t>(f)]);
  }

  clip_end_frame_ = static_cast<int>(eff_jq_.size()) - 1;

  // 2d. Optional smooth return to upright standing pose (preserving final yaw)
  const VecXd& last_q = raw_clip.joint_pos.back();
  const Vec3d& last_rp = raw_clip.root_pos.back();
  const Vec4d& last_rq = raw_clip.root_quat.back();

  VecXd tail_q = last_q;
  Vec4d tail_rq = last_rq;
  if (n_ret > 0) {
    const Vec4d q_upright_end = YawQuat(YawFromQuat(last_rq));
    for (int k = 0; k < n_ret; ++k) {
      const double frac = static_cast<double>(k + 1) / static_cast<double>(n_ret);
      const double s = 0.5 * (1.0 - std::cos(kPi * frac));
      eff_jq_.push_back(LerpVec(last_q, return_stand_pos, s));
      eff_rp_.push_back(last_rp);
      eff_rq_.push_back(QuatSlerp(last_rq, q_upright_end, s));
    }
    tail_q = return_stand_pos;
    tail_rq = q_upright_end;
  }

  // 2e. Tail static padding (when tail_hold_frames > 0, e.g. 12 >= K+2)
  for (int k = 0; k < n_tail; ++k) {
    eff_jq_.push_back(tail_q);
    eff_rp_.push_back(last_rp);
    eff_rq_.push_back(tail_rq);
  }

  total_frames_ = static_cast<int>(eff_jq_.size());

  // 3. Reset history buffers: repeat frame 0 across all H slots, a_prev = 0, frame_idx = 0
  a_prev_.assign(static_cast<size_t>(J_), 0.0);
  frame_idx_ = 0;
  obs_hist_.assign(static_cast<size_t>(H_ * P_), 0.0f);
  quat_hist_.assign(static_cast<size_t>(H_ * 8), 0.0f);

  std::vector<float> step_prop(static_cast<size_t>(P_), 0.0f);
  std::array<float, 8> step_quat{};
  BuildStep(q_cur, qd_cur, w_b_cur, q_imu0, step_prop.data(), step_quat.data());
  for (int h = 0; h < H_; ++h) {
    std::copy(step_prop.begin(), step_prop.end(), obs_hist_.begin() + h * P_);
    std::copy(step_quat.begin(), step_quat.end(), quat_hist_.begin() + h * 8);
  }

  double max_diff = 0.0;
  for (int j = 0; j < J_; ++j) {
    max_diff = std::max(max_diff, std::abs(raw_clip.joint_pos[0][static_cast<size_t>(j)] -
                                           q_cur[static_cast<size_t>(j)]));
  }

  ResetSummary summary;
  summary.delta_yaw_rad = delta_yaw;
  summary.max_init_joint_diff_rad = max_diff;
  summary.lead_in_frames = n_lead;
  summary.hold_first_frames = n_hold0;
  summary.clip_frames = raw_clip.num_frames;
  summary.return_frames = n_ret;
  summary.total_frames = total_frames_;
  return summary;
}

PartyMimicRuntime::ResetSummary PartyMimicRuntime::ResetStreaming(
    const VecXd& default_joint_pos, int history_steps, int goal_frames, bool align_yaw,
    const std::vector<VecXd>& window_jq, const std::vector<Vec3d>& window_rp,
    const std::vector<Vec4d>& window_rq, const VecXd& q_cur, const VecXd& qd_cur,
    const Vec3d& w_b_cur, const Vec4d& q_imu_pelvis_wxyz) {
  J_ = static_cast<int>(default_joint_pos.size());
  const int win = goal_frames + 2;
  if (static_cast<int>(window_jq.size()) != win || static_cast<int>(window_rp.size()) != win ||
      static_cast<int>(window_rq.size()) != win || static_cast<int>(q_cur.size()) != J_ ||
      static_cast<int>(qd_cur.size()) != J_) {
    throw std::runtime_error("PartyMimicRuntime::ResetStreaming: window or joint dimension mismatch");
  }
  H_ = history_steps;
  K_ = goal_frames;
  P_ = 3 * J_ + 6;
  q0_ = default_joint_pos;
  streaming_mode_ = true;
  stream_step_count_ = 0;

  const Vec4d q_imu0 = QuatNormalize(q_imu_pelvis_wxyz);
  double delta_yaw = 0.0;
  if (align_yaw) {
    delta_yaw = YawFromQuat(window_rq[0]) - YawFromQuat(q_imu0);
    delta_yaw = std::atan2(std::sin(delta_yaw), std::cos(delta_yaw));
  }
  delta_yaw_rad_ = delta_yaw;
  q_yaw_align_ = YawQuat(delta_yaw);

  eff_jq_ = window_jq;
  eff_rp_ = window_rp;
  eff_rq_ = window_rq;
  clip_start_frame_ = 0;
  clip_end_frame_ = 0;
  total_frames_ = win;

  a_prev_.assign(static_cast<size_t>(J_), 0.0);
  frame_idx_ = 0;
  obs_hist_.assign(static_cast<size_t>(H_ * P_), 0.0f);
  quat_hist_.assign(static_cast<size_t>(H_ * 8), 0.0f);

  std::vector<float> step_prop(static_cast<size_t>(P_), 0.0f);
  std::array<float, 8> step_quat{};
  BuildStep(q_cur, qd_cur, w_b_cur, q_imu0, step_prop.data(), step_quat.data());
  for (int h = 0; h < H_; ++h) {
    std::copy(step_prop.begin(), step_prop.end(), obs_hist_.begin() + h * P_);
    std::copy(step_quat.begin(), step_quat.end(), quat_hist_.begin() + h * 8);
  }

  double max_diff = 0.0;
  for (int j = 0; j < J_; ++j) {
    max_diff = std::max(max_diff, std::abs(window_jq[0][static_cast<size_t>(j)] -
                                           q_cur[static_cast<size_t>(j)]));
  }

  ResetSummary summary;
  summary.delta_yaw_rad = delta_yaw;
  summary.max_init_joint_diff_rad = max_diff;
  summary.total_frames = total_frames_;
  return summary;
}

Vec4d PartyMimicRuntime::AlignQuatToMotionFrame(const Vec4d& q_imu_pelvis_wxyz) const {
  return QuatNormalize(QuatMul(q_yaw_align_, QuatNormalize(q_imu_pelvis_wxyz)));
}

void PartyMimicRuntime::BuildStep(const VecXd& q, const VecXd& qd, const Vec3d& w_b,
                                  const Vec4d& q_imu_pelvis_wxyz, float* proprio_dst,
                                  float* quat_dst) const {
  const Vec4d q_motion = AlignQuatToMotionFrame(q_imu_pelvis_wxyz);
  const Mat3d R = QuatToMat(q_motion);
  // Projected gravity in body frame: -R[2, :] (exact match to f1_deploy_inputs.py)
  const Vec3d g_b{-R[6], -R[7], -R[8]};

  int idx = 0;
  for (int j = 0; j < J_; ++j) {
    const size_t uj = static_cast<size_t>(j);
    proprio_dst[idx++] = static_cast<float>(q[uj] - q0_[uj]);
  }
  for (int j = 0; j < J_; ++j) {
    proprio_dst[idx++] = static_cast<float>(qd[static_cast<size_t>(j)]);
  }
  for (int i = 0; i < 3; ++i) {
    proprio_dst[idx++] = static_cast<float>(w_b[static_cast<size_t>(i)]);
  }
  for (int i = 0; i < 3; ++i) {
    proprio_dst[idx++] = static_cast<float>(g_b[static_cast<size_t>(i)]);
  }
  for (int j = 0; j < J_; ++j) {
    proprio_dst[idx++] = static_cast<float>(a_prev_[static_cast<size_t>(j)]);
  }

  const Vec4d& rq_ref = eff_rq_[static_cast<size_t>(streaming_mode_ ? 0 : frame_idx_)];
  for (int i = 0; i < 4; ++i) {
    quat_dst[i] = static_cast<float>(q_motion[static_cast<size_t>(i)]);
    quat_dst[4 + i] = static_cast<float>(rq_ref[static_cast<size_t>(i)]);
  }
}

void PartyMimicRuntime::ActAndAdvance(const std::vector<float>& action) {
  if (static_cast<int>(action.size()) != J_) {
    throw std::runtime_error("PartyMimicRuntime::ActAndAdvance: action size mismatch");
  }
  for (int j = 0; j < J_; ++j) {
    a_prev_[static_cast<size_t>(j)] = static_cast<double>(action[static_cast<size_t>(j)]);
  }
  if (!streaming_mode_ && frame_idx_ + 1 < total_frames_) {
    ++frame_idx_;
  }
}

void PartyMimicRuntime::ActAndUpdateWindow(const std::vector<float>& action,
                                           const std::vector<VecXd>& window_jq,
                                           const std::vector<Vec3d>& window_rp,
                                           const std::vector<Vec4d>& window_rq) {
  const int win = K_ + 2;
  if (static_cast<int>(action.size()) != J_ || static_cast<int>(window_jq.size()) != win ||
      static_cast<int>(window_rp.size()) != win || static_cast<int>(window_rq.size()) != win) {
    throw std::runtime_error("PartyMimicRuntime::ActAndUpdateWindow: dimension mismatch");
  }
  for (int j = 0; j < J_; ++j) {
    a_prev_[static_cast<size_t>(j)] = static_cast<double>(action[static_cast<size_t>(j)]);
  }
  eff_jq_ = window_jq;
  eff_rp_ = window_rp;
  eff_rq_ = window_rq;
  frame_idx_ = 0;
  total_frames_ = win;
  ++stream_step_count_;
}

void PartyMimicRuntime::Observe(const VecXd& q, const VecXd& qd, const Vec3d& w_b,
                                const Vec4d& q_imu_pelvis_wxyz) {
  if (H_ > 1) {
    std::memmove(obs_hist_.data(), obs_hist_.data() + P_,
                 static_cast<size_t>((H_ - 1) * P_) * sizeof(float));
    std::memmove(quat_hist_.data(), quat_hist_.data() + 8,
                 static_cast<size_t>((H_ - 1) * 8) * sizeof(float));
  }
  BuildStep(q, qd, w_b, q_imu_pelvis_wxyz, obs_hist_.data() + (H_ - 1) * P_,
            quat_hist_.data() + (H_ - 1) * 8);
}

void PartyMimicRuntime::FillOnnxInputs(std::vector<float>& proprio,
                                       std::vector<float>& root_quat_hist,
                                       std::vector<float>& ref_joint_pos,
                                       std::vector<float>& ref_root) const {
  proprio = obs_hist_;
  root_quat_hist = quat_hist_;

  const int window = K_ + 2;
  ref_joint_pos.resize(static_cast<size_t>(window * J_));
  ref_root.resize(static_cast<size_t>(window * 7));

  const int base_idx = streaming_mode_ ? 0 : frame_idx_;
  for (int w = 0; w < window; ++w) {
    const int f = std::min(base_idx + w, total_frames_ - 1);
    const VecXd& jq = eff_jq_[static_cast<size_t>(f)];
    for (int j = 0; j < J_; ++j) {
      ref_joint_pos[static_cast<size_t>(w * J_ + j)] =
          static_cast<float>(jq[static_cast<size_t>(j)]);
    }
    const Vec3d& rp = eff_rp_[static_cast<size_t>(f)];
    const Vec4d& rq = eff_rq_[static_cast<size_t>(f)];
    const size_t rbase = static_cast<size_t>(w * 7);
    ref_root[rbase + 0] = static_cast<float>(rp[0]);
    ref_root[rbase + 1] = static_cast<float>(rp[1]);
    ref_root[rbase + 2] = static_cast<float>(rp[2]);
    ref_root[rbase + 3] = static_cast<float>(rq[0]);
    ref_root[rbase + 4] = static_cast<float>(rq[1]);
    ref_root[rbase + 5] = static_cast<float>(rq[2]);
    ref_root[rbase + 6] = static_cast<float>(rq[3]);
  }
}

}  // namespace xyber_x1_infer::rl_control_module::party_mimic

#pragma once

#include <algorithm>
#include <cstdint>
#include <cmath>

class PSVR2BC4ToNV12 {
public:
  PSVR2BC4ToNV12(uint32_t srcW, uint32_t dstW, uint32_t h) : m_srcWidth(srcW), m_dstWidth(dstW), m_height(h) {
    for (int i = 0; i < 256; ++i) {
      float luma = i / 255.0f;
      float processed = (std::pow(luma, 0.75f) * 2.0f) - 0.135f;
      m_lut[i] = static_cast<uint8_t>(std::max(0.0f, std::min(1.0f, processed)) * 255.0f);
    }
  }

  void convert(const void *leftData, const void *rightData, void *nv12Data) {
    const uint32_t sbsWidth = m_dstWidth * 2;
    uint8_t *outY = static_cast<uint8_t *>(nv12Data);

    processEye(static_cast<const uint8_t *>(leftData), outY, 0);
    processEye(static_cast<const uint8_t *>(rightData), outY, m_dstWidth);

    const size_t sbsYSize = static_cast<size_t>(sbsWidth) * m_height;
    std::memset(outY + sbsYSize, 128, sbsYSize / 2);
  }

private:
  static inline void writeBlock(uint64_t idx, const uint8_t pal[8], uint8_t *dst, uint32_t stride) {
    // clang-format off
    uint32_t r0 = uint32_t(pal[idx & 7]) | (uint32_t(pal[(idx >> 3) & 7]) << 8) |
                  (uint32_t(pal[(idx >> 6) & 7]) << 16) | (uint32_t(pal[(idx >> 9) & 7]) << 24);
    uint32_t r1 = uint32_t(pal[(idx >> 12) & 7]) | (uint32_t(pal[(idx >> 15) & 7]) << 8) |
                  (uint32_t(pal[(idx >> 18) & 7]) << 16) | (uint32_t(pal[(idx >> 21) & 7]) << 24);
    uint32_t r2 = uint32_t(pal[(idx >> 24) & 7]) | (uint32_t(pal[(idx >> 27) & 7]) << 8) |
                  (uint32_t(pal[(idx >> 30) & 7]) << 16) | (uint32_t(pal[(idx >> 33) & 7]) << 24);
    uint32_t r3 = uint32_t(pal[(idx >> 36) & 7]) | (uint32_t(pal[(idx >> 39) & 7]) << 8) |
                  (uint32_t(pal[(idx >> 42) & 7]) << 16) | (uint32_t(pal[(idx >> 45) & 7]) << 24);
    // clang-format on

    std::memcpy(dst, &r0, 4);
    std::memcpy(dst + stride, &r1, 4);
    std::memcpy(dst + static_cast<size_t>(stride) * 2, &r2, 4);
    std::memcpy(dst + static_cast<size_t>(stride) * 3, &r3, 4);
  }

  void processEye(const uint8_t *bc4Data, uint8_t *outY, uint32_t xOffset) {
    const uint32_t sbsWidth = m_dstWidth * 2;
    const uint32_t srcBlocksX = m_srcWidth / 4;
    const uint32_t dstBlocksX = m_dstWidth / 4;
    const uint32_t blocksY = m_height / 4;
    const uint8_t *lut = m_lut;

    for (uint32_t by = 0; by < blocksY; ++by) {
      const uint8_t *srcRow = bc4Data + static_cast<size_t>(by) * srcBlocksX * 8;
      uint8_t *dstRow = outY + static_cast<size_t>(by) * 4 * sbsWidth + xOffset;

      for (uint32_t bx = 0; bx < dstBlocksX; ++bx) {
        uint64_t raw;
        std::memcpy(&raw, srcRow + static_cast<size_t>(bx) * 8, 8);

        const uint32_t e0 = static_cast<uint32_t>(raw & 0xFFu);
        const uint32_t e1 = static_cast<uint32_t>((raw >> 8) & 0xFFu);
        uint8_t pal[8];
        pal[0] = lut[e0];
        pal[1] = lut[e1];

        // Fixed-point reciprocals for exact division without 64-bit mul/div:
        // 9363u = ceil(2^16 / 7) (exact for 0..1785), 13108u = ceil(2^16 / 5) (exact for 0..1275).
        if (e0 > e1) {
          pal[2] = lut[((6u * e0 + 1u * e1) * 9363u) >> 16];
          pal[3] = lut[((5u * e0 + 2u * e1) * 9363u) >> 16];
          pal[4] = lut[((4u * e0 + 3u * e1) * 9363u) >> 16];
          pal[5] = lut[((3u * e0 + 4u * e1) * 9363u) >> 16];
          pal[6] = lut[((2u * e0 + 5u * e1) * 9363u) >> 16];
          pal[7] = lut[((1u * e0 + 6u * e1) * 9363u) >> 16];
        } else {
          pal[2] = lut[((4u * e0 + 1u * e1) * 13108u) >> 16];
          pal[3] = lut[((3u * e0 + 2u * e1) * 13108u) >> 16];
          pal[4] = lut[((2u * e0 + 3u * e1) * 13108u) >> 16];
          pal[5] = lut[((1u * e0 + 4u * e1) * 13108u) >> 16];
          pal[6] = lut[0];
          pal[7] = lut[255];
        }

        writeBlock(raw >> 16, pal, dstRow + static_cast<size_t>(bx) * 4, sbsWidth);
      }
    }
  }

  uint32_t m_srcWidth, m_dstWidth, m_height;
  alignas(64) uint8_t m_lut[256];
};

typedef struct {
  double params[20];
} DistortionParameters;

inline void multiply_3x3_matrices(float *out, const float *a, const float *b) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      out[i * 3 + j] = a[i * 3 + 0] * b[0 * 3 + j] + a[i * 3 + 1] * b[1 * 3 + j] + a[i * 3 + 2] * b[2 * 3 + j];
    }
  }
}

inline void computeRotationMatrixFromAxisAngle(const float *axis_angle, float *out_matrix) {
  float x = axis_angle[0];
  float y = axis_angle[1];
  float z = axis_angle[2];
  float angle = axis_angle[3];

  float s = sinf(angle);
  float c = cosf(angle);
  float t = 1.0f - c;

  out_matrix[0] = t * x * x + c;
  out_matrix[1] = t * x * y + s * z;
  out_matrix[2] = t * x * z - s * y;

  out_matrix[3] = t * x * y - s * z;
  out_matrix[4] = t * y * y + c;
  out_matrix[5] = t * y * z + s * x;

  out_matrix[6] = t * x * z + s * y;
  out_matrix[7] = t * y * z - s * x;
  out_matrix[8] = t * z * z + c;
}

inline void applyDistortionTransform(float *out_xy, const DistortionParameters *d_params, float x_in, float y_in) {
  float x_sq = x_in * x_in;
  float y_sq = y_in * y_in;
  float r_sq = x_sq + y_sq;
  float two_xy = 2.0f * x_in * y_in;

  float r_sq_p4 = r_sq * r_sq * r_sq * r_sq;
  float r_sq_p5 = r_sq_p4 * r_sq;

  const float k1 = (float)d_params->params[0];
  const float k2 = (float)d_params->params[1];
  const float k3 = (float)d_params->params[4];
  const float k4 = (float)d_params->params[14];
  const float k5 = (float)d_params->params[15];
  const float k6 = (float)d_params->params[16];
  const float d1 = (float)d_params->params[5];
  const float d2 = (float)d_params->params[6];
  const float d3 = (float)d_params->params[7];
  const float d4 = (float)d_params->params[17];
  const float d5 = (float)d_params->params[18];
  const float d6 = (float)d_params->params[19];

  float numerator = (((k3 * r_sq + k2) * r_sq + k1) * r_sq) + k6 * r_sq_p5 * r_sq + k5 * r_sq_p5 + k4 * r_sq_p4 + 1.0f;
  float denominator = (((d3 * r_sq + d2) * r_sq + d1) * r_sq) + d6 * r_sq_p5 * r_sq + d5 * r_sq_p5 + d4 * r_sq_p4 + 1.0f;
  float rational_factor = numerator / denominator;

  const float p1 = (float)d_params->params[2];
  const float p2 = (float)d_params->params[3];
  const float c1 = (float)d_params->params[8];
  const float c2 = (float)d_params->params[9];
  const float c3 = (float)d_params->params[10];
  const float c4 = (float)d_params->params[11];

  float x_distorted = ((c2 * r_sq + c1) * r_sq) + (2.0f * x_sq + r_sq) * p2 + two_xy * p1 + rational_factor * x_in;
  float y_distorted = ((c4 * r_sq + c3) * r_sq) + (2.0f * y_sq + r_sq) * p1 + two_xy * p2 + rational_factor * y_in;

  float rot_x_angle = (float)d_params->params[12];
  float rot_y_angle = (float)d_params->params[13];

  float rot_x_axis_angle[] = {1.0f, 0.0f, 0.0f, rot_x_angle};
  float rot_y_axis_angle[] = {0.0f, 1.0f, 0.0f, rot_y_angle};

  float R_x[9], R_y[9], R_final[9];
  computeRotationMatrixFromAxisAngle(rot_x_axis_angle, R_x);
  computeRotationMatrixFromAxisAngle(rot_y_axis_angle, R_y);

  multiply_3x3_matrices(R_final, R_y, R_x);

  float x_rot = R_final[0] * x_distorted + R_final[1] * y_distorted + R_final[2];
  float y_rot = R_final[3] * x_distorted + R_final[4] * y_distorted + R_final[5];
  float z_rot = R_final[6] * x_distorted + R_final[7] * y_distorted + R_final[8];

  out_xy[0] = x_rot / z_rot;
  out_xy[1] = y_rot / z_rot;
}
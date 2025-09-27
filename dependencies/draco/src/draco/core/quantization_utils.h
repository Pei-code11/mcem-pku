// Copyright 2016 The Draco Authors.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// A set of classes for quantizing and dequantizing of floating point values
// into integers.
// The quantization works on all floating point numbers within (-range, +range)
// interval producing integers in range
// (-max_quantized_value, +max_quantized_value).

#ifndef DRACO_CORE_QUANTIZATION_UTILS_H_
#define DRACO_CORE_QUANTIZATION_UTILS_H_
#define FLT_MAX 3.402823466e+38F

#include <stdint.h>

#include <cmath>

#include "draco/core/macros.h"
#include "draco/mesh/mesh.h"

namespace draco {

// Class for quantizing single precision floating point values. The values
// should be centered around zero and be within interval (-range, +range), where
// the range is specified in the Init() method. Alternatively, the quantization
// can be defined by |delta| that specifies the distance between two quantized
// values. Note that the quantizer always snaps the values to the nearest
// integer value. E.g. for |delta| == 1.f, values -0.4f and 0.4f would be
// both quantized to 0 while value 0.6f would be quantized to 1. If a value
// lies exactly between two quantized states, it is always rounded up. E.g.,
// for |delta| == 1.f, value -0.5f would be quantized to 0 while 0.5f would be
// quantized to 1.
class Quantizer {
 public:
  Quantizer();
  void Init(float range, int32_t max_quantized_value);
  void Init(float delta);
  inline int32_t QuantizeFloat(float val) const {
    val *= inverse_delta_;
    return static_cast<int32_t>(floor(val + 0.5f));
  }
  inline int32_t operator()(float val) const { return QuantizeFloat(val); }

 private:
  float inverse_delta_;
};

// Class for dequantizing values that were previously quantized using the
// Quantizer class.
class Dequantizer {
 public:
  Dequantizer();

  // Initializes the dequantizer. Both parameters must correspond to the values
  // provided to the initializer of the Quantizer class.
  // Returns false when the initialization fails.
  bool Init(float range, int32_t max_quantized_value);

  // Initializes the dequantizer using the |delta| between two quantized values.
  bool Init(float delta);

  inline float DequantizeFloat(int32_t val) const {
    return static_cast<float>(val) * delta_;
  }
  inline float operator()(int32_t val) const { return DequantizeFloat(val); }

 private:
  float delta_;
};


class Geometry {
 public:
  Geometry(){};

// minimum precision parameter do not change
#define ZERO_TOLERANCE 1e-06F

  // computes the position of a point from triangle (v0,v1,v2) and barycentric
  // coordinates (u,v)
  static inline void triangleInterpolation(const Vec3& v0, const Vec3& v1,
                                           const Vec3& v2, float u, float v,
                                           Vec3& p) {
    p = v0 * (1.0f - u - v) + v1 * u + v2 * v;
  }

  // computes the position of a point from 2D triangle (v0,v1,v2) and
  // barycentric coordinates (u,v)
  static inline void triangleInterpolation(const Vec2& v0, const Vec2& v1,
                                           const Vec2& v2, float u, float v,
                                           Vec2& p) {
    p = v0 * (1.0f - u - v) + v1 * u + v2 * v;
  }

  // computes the normal to the triangle
  static inline void triangleNormal(const Vec3& v1, const Vec3& v2,
                                    const Vec3& v3, Vec3& n) {
    n = normalize(cross(v2 - v1, v3 - v1));
  }

  // Three dimentional triangle area
  static inline double triangleArea(const Vec3& v1, const Vec3& v2,
                                    const Vec3& v3) {
    return 0.5 * length(cross(v2 - v1, v3 - v1));
  }

  // Three dimentional triangle area
  static inline double triangleAreaXZ(const Vec3& v1, const Vec3& v2,
                                      const Vec3& v3) {
    return triangleArea(v1 * Vec3(1, 0, 1),  //
                        v2 * Vec3(1, 0, 1),  //
                        v3 * Vec3(1, 0, 1));
  }

  static inline double triangleAreaXY(const Vec3& v1, const Vec3& v2,
                                      const Vec3& v3) {
    return triangleArea(v1 * Vec3(1, 1, 0),  //
                        v2 * Vec3(1, 1, 0),  //
                        v3 * Vec3(1, 1, 0));
  }
  static inline double triangleAreaYZ(const Vec3& v1, const Vec3& v2,
                                      const Vec3& v3) {
    return triangleArea(v1 * Vec3(0, 1, 1),  //
                        v2 * Vec3(0, 1, 1),  //
                        v3 * Vec3(0, 1, 1));
  }

  // Two dimentional triangle area
  static inline double triangleArea(const Vec2& v1, const Vec2& v2,
                                    const Vec2& v3) {
    return 0.5 * length(cross(Vec3(v2 - v1, 0.0), Vec3(v3 - v1, 0.0)));
  }

  // computes the bounding box of the triangle
  static inline void triangleBBox(const Vec3& v1, const Vec3& v2,
                                  const Vec3& v3, Vec3& minPos, Vec3& maxPos) {
    minPos = {FLT_MAX, FLT_MAX, FLT_MAX};
    maxPos = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    minPos = min(v1, minPos);
    minPos = min(v2, minPos);
    minPos = min(v3, minPos);
    maxPos = max(v1, maxPos);
    maxPos = max(v2, maxPos);
    maxPos = max(v3, maxPos);
  }

  // if reset is false the minPos and maxPos will not be reset before processing
  // this permits to invoke the function on several point set and obtain the
  // global box
  static inline void computeBBox(const std::vector<float>& vertices,
                                 Vec3& minPos, Vec3& maxPos,
                                 bool reset = true) {
    if (reset) {
      minPos = {FLT_MAX, FLT_MAX, FLT_MAX};
      maxPos = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    }
    const size_t N = vertices.size() / 3;
    for (size_t i = 0; i < N; ++i) {
      for (size_t j = 0; j < 3; ++j) {
        float val = vertices[i * 3 + j];
        if (val < minPos[j]) minPos[j] = val;
        if (val > maxPos[j]) maxPos[j] = val;
      }
    }
  }

   static inline void computeBBox(const std::vector<double>& vertices,
                                 DVec3& minPos, DVec3& maxPos,
                                 bool reset = true) {
    if (reset) {
      minPos = {FLT_MAX, FLT_MAX, FLT_MAX};
      maxPos = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    }
    const size_t N = vertices.size() / 3;
    for (size_t i = 0; i < N; ++i) {
      for (size_t j = 0; j < 3; ++j) {
        float val = vertices[i * 3 + j];
        if (val < minPos[j]) minPos[j] = val;
        if (val > maxPos[j]) maxPos[j] = val;
      }
    }
  }

  static inline void computeBBox(const std::vector<float>& vertices,
                                 Vec2& minPos, Vec2& maxPos,
                                 bool reset = true) {
    if (reset) {
      minPos = {FLT_MAX, FLT_MAX};
      maxPos = {-FLT_MAX, -FLT_MAX};
    }
    const size_t N = vertices.size() / 2;
    for (size_t i = 0; i < N; ++i) {
      float x = vertices[i * 2];
      float y = vertices[i * 2 + 1];

      if (x < minPos.x) minPos.x = x;
      if (y < minPos.y) minPos.y = y;

      if (x > maxPos.x) maxPos.x = x;
      if (y > maxPos.y) maxPos.y = y;
    }
  }

  // if reset is false the minPos and maxPos will not be reset before processing
  // this permits to invoke the function on several point set and obtain the
  // global box
  static inline void computeBBox(const std::vector<Vec3>& vertices,
                                 Vec3& minPos, Vec3& maxPos,
                                 bool reset = true) {
    if (reset) {
      minPos = {FLT_MAX, FLT_MAX, FLT_MAX};
      maxPos = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    }
    for (size_t i = 0; i < vertices.size(); i++) {
      minPos = min(vertices[i], minPos);
      maxPos = max(vertices[i], maxPos);
    }
  }

    static inline void computeBBox(const std::vector<DVec3>& vertices,
                                 DVec3& minPos, DVec3& maxPos,
                                 bool reset = true) {
    if (reset) {
      minPos = {FLT_MAX, FLT_MAX, FLT_MAX};
      maxPos = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    }
    for (size_t i = 0; i < vertices.size(); i++) {
      minPos = min(vertices[i], minPos);
      maxPos = max(vertices[i], maxPos);
    }
  }

  static inline void computeBBox(const std::vector<Vec2>& vertices,
                                 Vec2& minPos, Vec2& maxPos,
                                 bool reset = true) {
    if (reset) {
      minPos = {FLT_MAX, FLT_MAX};
      maxPos = {-FLT_MAX, -FLT_MAX};
    }
    for (size_t i = 0; i < vertices.size(); i++) {
      minPos = min(vertices[i], minPos);
      maxPos = max(vertices[i], maxPos);
    }
  }

  // compute on count values from start index
  static inline void computeBBox(const std::vector<Vec3>& vertices,
                                 Vec3& minPos, Vec3& maxPos, size_t count,
                                 size_t startIdx = 0) {
    count = std::min(count, vertices.size());
    minPos = {FLT_MAX, FLT_MAX, FLT_MAX};
    maxPos = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    for (size_t i = startIdx; i < count; i++) {
      minPos = min(vertices[i], minPos);
      maxPos = max(vertices[i], maxPos);
    }
  }

    static inline void computeBBox(const std::vector<DVec3>& vertices,
                                 DVec3& minPos, DVec3& maxPos, size_t count,
                                 size_t startIdx = 0) {
    count = std::min(count, vertices.size());
    minPos = {FLT_MAX, FLT_MAX, FLT_MAX};
    maxPos = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
    for (size_t i = startIdx; i < count; i++) {
      minPos = min(vertices[i], minPos);
      maxPos = max(vertices[i], maxPos);
    }
  }

  static inline void computeBBox(const std::vector<Vec2>& vertices,
                                 Vec2& minPos, Vec2& maxPos, size_t count,
                                 size_t startIdx = 0) {
    count = std::min(count, vertices.size());
    minPos = {FLT_MAX, FLT_MAX};
    maxPos = {-FLT_MAX, -FLT_MAX};
    for (size_t i = startIdx; i < count; i++) {
      minPos = min(vertices[i], minPos);
      maxPos = max(vertices[i], maxPos);
    }
  }

  static inline void computeBBox(const Vec3& minPosA, const Vec3& maxPosA,
                                 const Vec3& minPosB, const Vec3& maxPosB,
                                 Vec3& minPos, Vec3& maxPos) {
    minPos = min(minPosA, minPosB);
    maxPos = max(maxPosA, maxPosB);
  }

   static inline void computeBBox(const DVec3& minPosA, const DVec3& maxPosA,
                                 const DVec3& minPosB, const DVec3& maxPosB,
                                 DVec3& minPos, DVec3& maxPos) {
    minPos = min(minPosA, minPosB);
    maxPos = max(maxPosA, maxPosB);
  }


  static inline void computeBBox(const Vec2& minPosA, const Vec2& maxPosA,
                                 const Vec2& minPosB, const Vec2& maxPosB,
                                 Vec2& minPos, Vec2& maxPos) {
    minPos = min(minPosA, minPosB);
    maxPos = max(maxPosA, maxPosB);
  }

  // transform the box into a cube bbox fitting original
  static inline void toCubicalBBox(Vec3& minPos, Vec3& maxPos) {
    const Vec3 halfSize = (maxPos - minPos) / 2.f;
    const Vec3 center = maxPos - halfSize;
    const float maxHalfSize =
        std::max(std::max(halfSize.x, halfSize.y), halfSize.z);
    minPos = center - Vec3(maxHalfSize, maxHalfSize, maxHalfSize);
    maxPos = center + Vec3(maxHalfSize, maxHalfSize, maxHalfSize);
  }

    static inline void toCubicalBBox(DVec3& minPos, DVec3& maxPos) {
    const DVec3 halfSize = (maxPos - minPos) / 2.f;
    const DVec3 center = maxPos - halfSize;
    const float maxHalfSize =
        std::max(std::max(halfSize.x, halfSize.y), halfSize.z);
    minPos = center - DVec3(maxHalfSize, maxHalfSize, maxHalfSize);
    maxPos = center + DVec3(maxHalfSize, maxHalfSize, maxHalfSize);
  }

  // Compute barycentric coordinates (u, v, w)~res(x,y,z) for
  // point p with respect to triangle (a, b, c)
  // return true if point is inside the triangle
  static bool getBarycentric(Vec2 p, Vec2 a, Vec2 b, Vec2 c, Vec3& res);

  // return true if there is an intersection
  // and res will contain t (the parameter on the ray to intersection)
  // and u,v the barycentric of the intersection on the triangle surface
  static bool evalRayTriangle(const Vec3& rayOrigin, const Vec3& rayDirection,
                              const Vec3& v0, const Vec3& v1, const Vec3& v2,
                              Vec3& res, float epsilon = ZERO_TOLERANCE);

  // https://github.com/autonomousvision/occupancy_flow/blob/master/im2mesh/utils/libvoxelize/tribox2.h
  /********************************************************/
  /* AABB-triangle overlap test code                      */
  /* by Tomas Akenine-M?ller                              */
  /* Function: int triBoxOverlap(float boxcenter[3],      */
  /*          float boxhalfsize[3],float triverts[3][3]); */
  /* History:                                             */
  /*   2001-03-05: released the code in its first version */
  /*   2001-06-18: changed the order of the tests, faster */
  /*                                                      */
  /* Acknowledgement: Many thanks to Pierre Terdiman for  */
  /* suggestions and discussions on how to optimize code. */
  /* Thanks to David Hunt for finding a ">="-bug!         */
  /********************************************************/

  /*
  Copyright 2020 Tomas Akenine-M?ller

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice and this permission notice shall be included in all
  copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
  SOFTWARE.
  */

  static inline int planeBoxOverlap(Vec3& normal, float d, const Vec3& maxbox) {
    Vec3 vmin, vmax;
    for (int q = 0; q < 3; q++) {
      if (normal[q] > 0.0f) {
        vmin[q] = -maxbox[q];
        vmax[q] = maxbox[q];
      } else {
        vmin[q] = maxbox[q];
        vmax[q] = -maxbox[q];
      }
    }
    if (dotVec3(normal, vmin) + d > 0.0f) {
      return 0;
    }
    if (dotVec3(normal, vmax) + d >= 0.0f) {
      return 1;
    }
    return 0;
  }

  static inline bool triangleBoxIntersection(const Vec3& pmin, const Vec3& pmax,
                                             const Vec3& a, const Vec3& b,
                                             const Vec3& c) {
    const Vec3 halfsize = (pmax - pmin) / 2.f;
    const Vec3 center = pmax - halfsize;

    // use separating axis theorem to test overlap between triangle and box need
    // to test for overlap in these directions: 1) the {x,y,z}-directions
    // (actually, since we use the AABB of the triangle we do not even need to
    // test these) 2) normal of the triangle 3) crossproduct(edge from tri,
    // {x,y,z}-directin)  this gives 3x3=9 more tests This is the fastest branch
    // on Sun  move everything so that the boxcenter is in (0,0,0) compute
    // vertices and triangle edges
    Vec3 v0 = a - center, v1 = b - center, v2 = c - center;
    Vec3 e0 = v1 - v0, e1 = v2 - v1, e2 = v0 - v2;

    // Bullet 3:
    //  test the 9 tests first (this was faster)
#define AXISTEST(i, j, va, vb, e)                                              \
  {                                                                            \
    auto pa = e[i] * va[j] - e[j] * va[i], pb = e[i] * vb[j] - e[j] * vb[i];   \
    float rad = std::fabs(e[i]) * halfsize[j] + std::fabs(e[j]) * halfsize[i]; \
    if (std::min(pa, pb) > rad || std::max(pa, pb) < -rad) {                   \
      return 0;                                                                \
    }                                                                          \
  }
    AXISTEST(2, 1, v0, v2, e0);
    AXISTEST(2, 1, v0, v2, e1);
    AXISTEST(2, 1, v0, v1, e2);

    AXISTEST(0, 2, v0, v2, e0);
    AXISTEST(0, 2, v0, v2, e1);
    AXISTEST(0, 2, v0, v1, e2);

    AXISTEST(1, 0, v1, v2, e0);
    AXISTEST(1, 0, v0, v1, e1);
    AXISTEST(1, 0, v1, v2, e2);

    // Bullet 1:
    //  first test overlap in the {x,y,z}-directions find min, max of the
    //  triangle each direction, and test for overlap in that direction -- this
    //  is equivalent to testing a minimal AABB around  the triangle against the
    //  AABB

    // test in XYZ-direction
    Vec3 vmin = min(v0, min(v1, v2));
    Vec3 vmax = max(v0, max(v1, v2));
    if (vmin[0] > halfsize[0] || vmax[0] < -halfsize[0]) {
      return 0;
    }
    if (vmin[1] > halfsize[1] || vmax[1] < -halfsize[1]) {
      return 0;
    }
    if (vmin[2] > halfsize[2] || vmax[2] < -halfsize[2]) {
      return 0;
    }

    // Bullet 2:
    //  test if the box intersects the plane of the triangle  compute plane
    //  equation of triangle: normal*x+d=0
    Vec3 normal = cross(e0, e1);
    float d = -dotVec3(normal, v0);
    if (!planeBoxOverlap(normal, d, halfsize)) {
      return 0;
    }
    return 1;  // box and triangle overlaps
  }
};

}  // namespace draco

#endif  // DRACO_CORE_QUANTIZATION_UTILS_H_

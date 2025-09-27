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
#ifndef DRACO_MESH_MESH_H_
#define DRACO_MESH_MESH_H_
#define MAX_COUNT 4

#include <memory>
#include <set>
#include <unordered_map>

#include "draco/attributes/geometry_indices.h"
#include "draco/core/hash_utils.h"
#include "draco/core/macros.h"
#include "draco/core/status.h"
#include "draco/draco_features.h"
#ifdef DRACO_TRANSCODER_SUPPORTED
#include "draco/material/material_library.h"
#include "draco/mesh/mesh_features.h"
#include "draco/mesh/mesh_indices.h"
#include "draco/metadata/structural_metadata.h"
#endif
#include "draco/point_cloud/point_cloud.h"

struct Vec2;

struct DVec2 {
  double x, y;

  DVec2() : x(0.0), y(0.0) {}
  DVec2(double x_, double y_) : x(x_), y(y_) {}
  DVec2(const float *data) : x(data[0]), y(data[1]) {}

  double &operator[](int index) {
    assert(index >= 0 && index < 2);
    return (index == 0) ? x : y;
  }

  const double &operator[](int index) const {
    assert(index >= 0 && index < 2);
    return (index == 0) ? x : y;
  }
  DVec2 &operator+=(const DVec2 &rhs) {
    x += rhs.x;
    y += rhs.y;
    return *this;
  }

  DVec2 operator+(const DVec2 &rhs) const {
    return DVec2(x + rhs.x, y + rhs.y);
  }

  DVec2 operator+(double v) const { return DVec2(x + v, y + v); }

  DVec2 operator-(const DVec2 &rhs) const {
    return DVec2(x - rhs.x, y - rhs.y);
  }

  DVec2 operator*(double s) const { return DVec2(x * s, y * s); }

  DVec2 operator/(double v) const { return DVec2(x / v, y / v); }

  DVec2 &operator*=(double s) {
    x *= s;
    y *= s;
    return *this;
  }

  DVec2 &operator+=(const Vec2 &v);

  DVec2(const Vec2 &d);
};

struct Vec2 {
  float x, y;

  Vec2() : x(0.0f), y(0.0f) {}
  Vec2(float x_, float y_) : x(x_), y(y_) {}
  Vec2(const float *data) : x(data[0]), y(data[1]) {}

  float &operator[](int i) { return (i == 0) ? x : y; }
  const float &operator[](int i) const { return (i == 0) ? x : y; }

  Vec2 operator+(const Vec2 &rhs) const { return Vec2(x + rhs.x, y + rhs.y); }

  Vec2 operator-(const Vec2 &rhs) const { return Vec2(x - rhs.x, y - rhs.y); }

  Vec2 operator/(float v) const { return Vec2(x / v, y / v); }

  Vec2 operator*(float s) const { return Vec2(x * s, y * s); }

  Vec2 operator*(double s) const { return Vec2(x * s, y * s); }

  Vec2 &operator+=(const Vec2 &rhs) {
    x += rhs.x;
    y += rhs.y;
    return *this;
  }

  Vec2 &operator-=(const Vec2 &rhs) {
    x -= rhs.x;
    y -= rhs.y;
    return *this;
  }

  Vec2(const DVec2 &d)
      : x(static_cast<float>(d.x)), y(static_cast<float>(d.y)) {}
};

inline Vec2 round(const Vec2 &v) {
  return Vec2(std::round(v.x), std::round(v.y));
}

inline DVec2 &DVec2::operator+=(const Vec2 &v) {
  x += static_cast<double>(v.x);
  y += static_cast<double>(v.y);
  return *this;
}

inline DVec2::DVec2(const Vec2 &d)
    : x(static_cast<double>(d.x)), y(static_cast<double>(d.y)) {}

inline double length(const DVec2 &v) {
  return std::sqrt(v.x * v.x + v.y * v.y);
}
struct Vec3;

struct DVec3 {
  double x, y, z;

  DVec3() : x(0.0), y(0.0), z(0.0) {}
  DVec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
  DVec3(const double *data) : x(data[0]), y(data[1]), z(data[2]) {}

  double &operator[](int index) {
    if (index == 0) return x;
    if (index == 1) return y;
    if (index == 2) return z;
    throw std::out_of_range("DVec3 index out of range");
  }

  const double &operator[](int index) const {
    if (index == 0) return x;
    if (index == 1) return y;
    if (index == 2) return z;
    throw std::out_of_range("DVec3 index out of range");
  }

  bool operator<(const DVec3 &other) const {
    if (x != other.x) return x < other.x;
    if (y != other.y) return y < other.y;
    return z < other.z;
  }

  bool operator>(const DVec3 &other) const { return other < *this; }

  DVec3 &operator+=(const Vec3 &v);

  DVec3 &operator+=(const DVec3 &rhs) {
    x += rhs.x;
    y += rhs.y;
    z += rhs.z;
    return *this;
  }

  DVec3 operator+(const DVec3 &rhs) const {
    return DVec3(x + rhs.x, y + rhs.y, z + rhs.z);
  }
  DVec3 operator+(const double d) const { return DVec3(x + d, y + d, z + d); }
  DVec3 operator-(const DVec3 &rhs) const {
    return DVec3(x - rhs.x, y - rhs.y, z - rhs.z);
  }

  DVec3 operator*(double s) const { return DVec3(x * s, y * s, z * s); }

  DVec3 &operator*=(double s) {
    x *= s;
    y *= s;
    z *= s;
    return *this;
  }
  DVec3 operator/(double v) const { return DVec3(x / v, y / v, z / v); }

    inline DVec3 round( DVec3 &v) {
    return DVec3(std::round(v.x), std::round(v.y), std::round(v.z));
  }

  DVec3(const Vec3 &d);
};

struct Vec3 {
  float x, y, z;

  Vec3() : x(0.0f), y(0.0f), z(0.0f) {}
  Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
  Vec3(const float *data) : x(data[0]), y(data[1]), z(data[2]) {}

  float &operator[](int i) {
    switch (i) {
      case 0:
        return x;
      case 1:
        return y;
      default:
        return z;
    }
  }
  const float &operator[](int i) const {
    switch (i) {
      case 0:
        return x;
      case 1:
        return y;
      default:
        return z;
    }
  }

  Vec3 operator+(const Vec3 &rhs) const {
    return Vec3(x + rhs.x, y + rhs.y, z + rhs.z);
  }

  Vec3 operator-(const Vec3 &rhs) const {
    return Vec3(x - rhs.x, y - rhs.y, z - rhs.z);
  }

  Vec3 &operator+=(const Vec3 &rhs) {
    x += rhs.x;
    y += rhs.y;
    z += rhs.z;
    return *this;
  }
  Vec3 operator/(float v) const { return Vec3(x / v, y / v, z / v); }

  Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }

  Vec3 operator*(const Vec3 &rhs) const {
    return Vec3(x * rhs.x, y * rhs.y, z * rhs.z);
  }

  float dot(const Vec3 &rhs) const { return x * rhs.x + y * rhs.y + z * rhs.z; }

  Vec3(const Vec2 &v2, float z_) : x(v2.x), y(v2.y), z(z_) {}

  Vec3(const DVec3 &d)
      : x(static_cast<float>(d.x)),
        y(static_cast<float>(d.y)),
        z(static_cast<float>(d.z)) {}
};

inline Vec3 min(const Vec3 &a, const Vec3 &b) {
  return Vec3(std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z));
}

inline Vec3 max(const Vec3 &a, const Vec3 &b) {
  return Vec3(std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z));
}

inline Vec2 min(const Vec2 &a, const Vec2 &b) {
  return Vec2(std::min(a.x, b.x), std::min(a.y, b.y));
}

inline Vec2 max(const Vec2 &a, const Vec2 &b) {
  return Vec2(std::max(a.x, b.x), std::max(a.y, b.y));
}

inline Vec3 cross(const Vec3 &a, const Vec3 &b) {
  return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
              a.x * b.y - a.y * b.x);
}

inline float length(const Vec3 &v) {
  return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

inline Vec3 normalize(const Vec3 &v) {
  float len = length(v);
  if (len > 0.0f)
    return Vec3(v.x / len, v.y / len, v.z / len);
  else
    return Vec3(0.0f, 0.0f, 0.0f);
}
inline DVec3::DVec3(const Vec3 &d)
    : x(static_cast<double>(d.x)),
      y(static_cast<double>(d.y)),
      z(static_cast<double>(d.z)) {}

inline DVec3 &DVec3::operator+=(const Vec3 &other) {
  x += static_cast<double>(other.x);
  y += static_cast<double>(other.y);
  z += static_cast<double>(other.z);
  return *this;
}

inline Vec3 round(const Vec3 &v) {
  return Vec3(std::round(v.x), std::round(v.y), std::round(v.z));
}

inline Vec3 floor(const DVec3 &d) {
  return Vec3(std::floor(d.x), std::floor(d.y), std::floor(d.z));
}

inline Vec2 floor(const DVec2 &d) {
  return Vec2(std::floor(d.x), std::floor(d.y));
}
inline double dotDVec2(const DVec2 &a, const DVec2 &b) {
  return a.x * b.x + a.y * b.y;
}

inline double dotDVec3(const DVec3 &a, const DVec3 &b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline double dotVec3(const Vec3 &a, const Vec3 &b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

namespace draco {

// List of different variants of mesh attributes.
enum MeshAttributeElementType {
  // All corners attached to a vertex share the same attribute value. A typical
  // example are the vertex positions and often vertex colors.
  MESH_VERTEX_ATTRIBUTE = 0,
  // The most general attribute where every corner of the mesh can have a
  // different attribute value. Often used for texture coordinates or normals.
  MESH_CORNER_ATTRIBUTE,
  // All corners of a single face share the same value.
  MESH_FACE_ATTRIBUTE
};

// Mesh class can be used to represent general triangular meshes. Internally,
// Mesh is just an extended PointCloud with extra connectivity data that defines
// what points are connected together in triangles.
class Mesh : public PointCloud {
 public:
  typedef std::array<PointIndex, 3> Face;

  Mesh();

#ifdef DRACO_TRANSCODER_SUPPORTED
  // Copies all data from the |src| mesh.
  void Copy(const Mesh &src);
#endif

  void AddFace(const Face &face) { faces_.push_back(face); }

  void SetFace(FaceIndex face_id, const Face &face) {
    if (face_id >= static_cast<uint32_t>(faces_.size())) {
      faces_.resize(face_id.value() + 1, Face());
    }
    faces_[face_id] = face;
  }

  // Sets the total number of faces. Creates new empty faces or deletes
  // existing ones if necessary.
  void SetNumFaces(size_t num_faces) { faces_.resize(num_faces, Face()); }

  FaceIndex::ValueType num_faces() const {
    return static_cast<uint32_t>(faces_.size());
  }
  const Face &face(FaceIndex face_id) const {
    DRACO_DCHECK_LE(0, face_id.value());
    DRACO_DCHECK_LT(face_id.value(), static_cast<int>(faces_.size()));
    return faces_[face_id];
  }

  void SetAttribute(int att_id, std::unique_ptr<PointAttribute> pa) override {
    PointCloud::SetAttribute(att_id, std::move(pa));
    if (static_cast<int>(attribute_data_.size()) <= att_id) {
      attribute_data_.resize(att_id + 1);
    }
  }

  void DeleteAttribute(int att_id) override {
    PointCloud::DeleteAttribute(att_id);
    if (att_id >= 0 && att_id < static_cast<int>(attribute_data_.size())) {
      attribute_data_.erase(attribute_data_.begin() + att_id);
    }
#ifdef DRACO_TRANSCODER_SUPPORTED
    UpdateMeshFeaturesAfterDeletedAttribute(att_id);
#endif
  }

#ifdef DRACO_TRANSCODER_SUPPORTED
  // Adds a point attribute |att| to the mesh and returns the index of the
  // newly inserted attribute. Attribute connectivity data is specified in
  // |corner_to_value| array that contains mapping between face corners and
  // attribute value indices.
  // The purpose of this function is to allow users to add attributes with
  // arbitrary connectivity to an existing mesh. New points will be
  // automatically created if needed.
  int32_t AddAttributeWithConnectivity(
      std::unique_ptr<PointAttribute> att,
      const IndexTypeVector<CornerIndex, AttributeValueIndex> &corner_to_value);

  // Adds a point attribute |att| to the mesh and returns the index of the
  // newly inserted attribute. The inserted attribute must have the same
  // connectivity as the position attribute of the mesh (that is, the attribute
  // values are defined per-vertex). Each attribute value entry in |att|
  // corresponds to the corresponding attribute value entry in the position
  // attribute (AttributeValueIndex in both attributes refer to the same
  // spatial vertex).
  // Returns -1 in case of error.
  int32_t AddPerVertexAttribute(std::unique_ptr<PointAttribute> att);

  // Removes points that are not mapped to any face of the mesh. All attribute
  // values are going to be removed as well.
  void RemoveIsolatedPoints();

  // Adds a point attribute |att| to the mesh and returns the index of the
  // newly inserted attribute. Attribute values are mapped 1:1 to face indices.
  // Returns -1 in case of error.
  int32_t AddPerFaceAttribute(std::unique_ptr<PointAttribute> att);
#endif  // DRACO_TRANSCODER_SUPPORTED

  MeshAttributeElementType GetAttributeElementType(int att_id) const {
    return attribute_data_[att_id].element_type;
  }

  void SetAttributeElementType(int att_id, MeshAttributeElementType et) {
    attribute_data_[att_id].element_type = et;
  }

  // Returns the point id of for a corner |ci|.
  inline PointIndex CornerToPointId(int ci) const {
    if (ci < 0 || static_cast<uint32_t>(ci) == kInvalidCornerIndex.value()) {
      return kInvalidPointIndex;
    }
    return this->face(FaceIndex(ci / 3))[ci % 3];
  }

  // Returns the point id of a corner |ci|.
  inline PointIndex CornerToPointId(CornerIndex ci) const {
    return this->CornerToPointId(ci.value());
  }

  struct AttributeData {
    AttributeData() : element_type(MESH_CORNER_ATTRIBUTE) {}
    MeshAttributeElementType element_type;
  };

#ifdef DRACO_TRANSCODER_SUPPORTED
  void SetName(const std::string &name) { name_ = name; }
  const std::string &GetName() const { return name_; }
  const MaterialLibrary &GetMaterialLibrary() const {
    return material_library_;
  }
  MaterialLibrary &GetMaterialLibrary() { return material_library_; }

  // Removes all materials that are not referenced by any face of the mesh.
  // Optional argument |remove_unused_material_indices| can be used to control
  // whether unusued material indices are removed as well (default = true).
  // If material indices are not removed, the unused material indices will
  // point to empty (default) materials.
  void RemoveUnusedMaterials();
  void RemoveUnusedMaterials(bool remove_unused_material_indices);

  // Library that contains non-material textures.
  const TextureLibrary &GetNonMaterialTextureLibrary() const {
    return non_material_texture_library_;
  }
  TextureLibrary &GetNonMaterialTextureLibrary() {
    return non_material_texture_library_;
  }

  // Mesh feature ID sets as defined by EXT_mesh_features glTF extension.
  MeshFeaturesIndex AddMeshFeatures(
      std::unique_ptr<MeshFeatures> mesh_features) {
    mesh_features_.push_back(std::move(mesh_features));
    mesh_features_material_mask_.push_back({});
    return MeshFeaturesIndex(mesh_features_.size() - 1);
  }
  int NumMeshFeatures() const { return mesh_features_.size(); }
  const MeshFeatures &GetMeshFeatures(MeshFeaturesIndex index) const {
    return *mesh_features_[index];
  }
  MeshFeatures &GetMeshFeatures(MeshFeaturesIndex index) {
    return *mesh_features_[index];
  }

  // Removes mesh features from the mesh. Note that removing a mesh feature does
  // not delete any associated data such as vertex attributes or feature
  // textures.
  void RemoveMeshFeatures(MeshFeaturesIndex index) {
    mesh_features_.erase(mesh_features_.begin() + index.value());
    mesh_features_material_mask_.erase(mesh_features_material_mask_.begin() +
                                       index.value());
  }

  // Returns true if an attribute with |att_id| is being used by any mesh
  // features attached to the mesh.
  bool IsAttributeUsedByMeshFeatures(int att_id) const;

  // Restricts given mesh features to faces mapped to a material with
  // |material_index|. Note that single mesh features can be restricted to
  // multiple materials.
  void AddMeshFeaturesMaterialMask(MeshFeaturesIndex index,
                                   int material_index) {
    mesh_features_material_mask_[index].push_back(material_index);
  }

  size_t NumMeshFeaturesMaterialMasks(MeshFeaturesIndex index) const {
    return mesh_features_material_mask_[index].size();
  }
  int GetMeshFeaturesMaterialMask(MeshFeaturesIndex index,
                                  int mask_index) const {
    return mesh_features_material_mask_[index][mask_index];
  }

  // Updates mesh features texture pointer to point to a new |texture_library|.
  // The current texture pointer is used to determine the texture index in the
  // new texture library via a given |texture_to_index_map|.
  static void UpdateMeshFeaturesTexturePointer(
      const std::unordered_map<const Texture *, int> &texture_to_index_map,
      TextureLibrary *texture_library, MeshFeatures *mesh_features);

  // Copies over mesh features from |source_mesh| and stores them in
  // |target_mesh| as long as the mesh features material mask is valid for
  // given |material_index|.
  static void CopyMeshFeaturesForMaterial(const Mesh &source_mesh,
                                          Mesh *target_mesh,
                                          int material_index);

  // Structural metadata.
  const StructuralMetadata &GetStructuralMetadata() const {
    return structural_metadata_;
  }
  StructuralMetadata &GetStructuralMetadata() { return structural_metadata_; }

  // Property attributes indices as defined by EXT_structural_metadata glTF
  // extension.
  int AddPropertyAttributesIndex(int property_attribute_index) {
    property_attributes_.push_back(property_attribute_index);
    property_attributes_material_mask_.push_back({});
    return property_attributes_.size() - 1;
  }
  int NumPropertyAttributesIndices() const {
    return property_attributes_.size();
  }
  const int &GetPropertyAttributesIndex(int index) const {
    return property_attributes_[index];
  }
  int &GetPropertyAttributesIndex(int index) {
    return property_attributes_[index];
  }
  void RemovePropertyAttributesIndex(int index) {
    property_attributes_.erase(property_attributes_.begin() + index);
    property_attributes_material_mask_.erase(
        property_attributes_material_mask_.begin() + index);
  }

  // Restricts given property attributes indices to faces mapped to a material
  // with |material_index|. Note that single property attribute can be
  // restricted to multiple materials.
  void AddPropertyAttributesIndexMaterialMask(int index, int material_index) {
    property_attributes_material_mask_[index].push_back(material_index);
  }

  size_t NumPropertyAttributesIndexMaterialMasks(int index) const {
    return property_attributes_material_mask_[index].size();
  }
  int GetPropertyAttributesIndexMaterialMask(int index, int mask_index) const {
    return property_attributes_material_mask_[index][mask_index];
  }

  // Copies over property attributes indices from |source_mesh| and stores them
  // in |target_mesh| as long as the property attributes indices material mask
  // is valid for given |material_index|.
  static void CopyPropertyAttributesIndicesForMaterial(const Mesh &source_mesh,
                                                       Mesh *target_mesh,
                                                       int material_index);
#endif  // DRACO_TRANSCODER_SUPPORTED

 protected:
#ifdef DRACO_ATTRIBUTE_INDICES_DEDUPLICATION_SUPPORTED
  // Extends the point deduplication to face corners. This method is called from
  // the PointCloud::DeduplicatePointIds() and it remaps all point ids stored in
  // |faces_| to the new deduplicated point ids using the map |id_map|.
  void ApplyPointIdDeduplication(
      const IndexTypeVector<PointIndex, PointIndex> &id_map,
      const std::vector<PointIndex> &unique_point_ids) override;
#endif

  // Exposes |faces_|. Use |faces_| at your own risk. DO NOT store the
  // reference: the |faces_| object is destroyed with the mesh.
  IndexTypeVector<FaceIndex, Face> &faces() { return faces_; }

 private:
#ifdef DRACO_TRANSCODER_SUPPORTED
  // Updates attribute indices associated to all mesh features after a mesh
  // attribute is deleted.
  void UpdateMeshFeaturesAfterDeletedAttribute(int att_id);
#endif
  // Mesh specific per-attribute data.
  std::vector<AttributeData> attribute_data_;

  // Vertex indices valid for all attributes. Each attribute has its own map
  // that converts vertex indices into attribute indices.
  IndexTypeVector<FaceIndex, Face> faces_;

#ifdef DRACO_TRANSCODER_SUPPORTED
  // Mesh name.
  std::string name_;

  // Materials applied to to this mesh.
  MaterialLibrary material_library_;

  // Sets of feature IDs as defined by EXT_mesh_features glTF extension.
  IndexTypeVector<MeshFeaturesIndex, std::unique_ptr<MeshFeatures>>
      mesh_features_;

  // When the Mesh contains multiple materials, |mesh_features_material_mask_|
  // can be used to limit specific MeshFeaturesIndex to a vector of material
  // indices. If for a given mesh feature index, the material indices are empty,
  // the corresponding mesh features are applied to the entire mesh.
  IndexTypeVector<MeshFeaturesIndex, std::vector<int>>
      mesh_features_material_mask_;

  // Indices pointing to property attributes in draco::StructuralMetadata.
  std::vector<int> property_attributes_;

  // When the Mesh contains multiple materials, this mask can be used to limit
  // specific index into |property_attributes_| to a vector of material indices.
  // If for a given property attributes index, the material indices are empty,
  // the corresponding property attributes are applied to the entire mesh.
  std::vector<std::vector<int>> property_attributes_material_mask_;

  // Texture library for storing non-material textures used by this mesh, e.g.,
  // textures containing mesh feature IDs of EXT_mesh_features glTF extension.
  // If the mesh is part of the scene then the textures are stored in the scene.
  // Note that mesh features contain pointers to non-material textures. It is
  // responsibility of class user to update these pointers when updating the
  // textures. See Mesh::Copy() for example.
  TextureLibrary non_material_texture_library_;

  // Structural metadata defined by the EXT_structural_metadata glTF extension.
  StructuralMetadata structural_metadata_;
#endif  // DRACO_TRANSCODER_SUPPORTED
  friend struct MeshHasher;
};

// Functor for computing a hash from data stored within a mesh.
// Note that this can be quite slow. Two meshes will have the same hash only
// when they have exactly the same connectivity and attribute values.
struct MeshHasher {
  size_t operator()(const Mesh &mesh) const {
    PointCloudHasher pc_hasher;
    size_t hash = pc_hasher(mesh);
    // Hash faces.
    for (FaceIndex i(0); i < static_cast<uint32_t>(mesh.faces_.size()); ++i) {
      for (int j = 0; j < 3; ++j) {
        hash = HashCombine(mesh.faces_[i][j].value(), hash);
      }
    }
    return hash;
  }
};

class Model {
 public:
  std::string header;                 // mostly for OBJ material
  std::vector<std::string> comments;  // mostly for PLY
  std::vector<float> vertices;        // vertex positions (x,y,z)
  std::vector<float> uvcoords;        // vertex uv coordinates (u,v)
  std::vector<float> normals;         // vertex normals (x,y,z)
  std::vector<float> colors;          // vertex colors (r,g,b)
  std::vector<float> faceNormals;     // per triangle normals (x,y,z)
  std::vector<int> triangles;         // triangle position indices
  std::vector<int> trianglesuv;       // triangle uv indices

  // topology/neighborhood information
  // set of triangle associated with a vertex index (the key)
  std::map<size_t, std::set<size_t>> perVertexTriangles;
  // set of triangles sharing at least one vertex with the key triangle
  std::map<size_t, std::set<size_t>> perTriangleNeighborTriangles;
  // set of triangles sharing two vertices with the key triangle (i.e. connected
  // by an adge)
  std::map<size_t, std::set<size_t>> perTriangleEdgeNeighborTriangles;
  // set of triangles which have at least one non-manifold edge
  std::set<size_t> nonManifoldTriangles;
  // set of non manifold vertices
  std::set<size_t> nonManifoldVertices;

  // ctor
  Model() {}

  // purge everything
  inline void reset(void) {
    header = "";
    comments.clear();
    vertices.clear();
    uvcoords.clear();
    normals.clear();
    faceNormals.clear();
    triangles.clear();
    trianglesuv.clear();
    perVertexTriangles.clear();
    // following are updated by computeNeighborTriangles
    perTriangleNeighborTriangles.clear();
    perTriangleEdgeNeighborTriangles.clear();
    nonManifoldTriangles.clear();
    nonManifoldVertices.clear();
  }
  // a model that has at least vertices but no topology
  bool isPointCloud(void) const { return hasVertices() && !hasTriangles(); }
  // a model that has at least vertices and a topology
  bool isMesh(void) const { return hasVertices() && hasTriangles(); }

  bool hasTriangles(void) const {
    return (triangles.size() != 0) && (triangles.size() % 3 == 0);
  }
  bool hasVertices(void) const {
    return (vertices.size() != 0) && (vertices.size() % 3 == 0);
  }
  bool hasColors(void) const {
    return hasVertices() && colors.size() == vertices.size();
  }

  bool hasUvCoords(void) const {
    return uvcoords.size() != 0 && uvcoords.size() % 2 == 0 &&
           ((trianglesuv.size() != 0 && trianglesuv.size() % 3 == 0) ||
            (hasVertices() && uvcoords.size() / 2 == vertices.size() / 3));
  }

  // return true if model has vertex normals
  bool hasNormals(void) const { return hasVertexNormals(); }
  // return true if model has vertex normals
  bool hasVertexNormals(void) const {
    return hasVertices() && normals.size() == vertices.size();
  }
  // return true if model has face normals
  bool hasTriangleNormals(void) const {
    return hasTriangles() && faceNormals.size() == triangles.size();
  }

  // return the number of triangles
  inline size_t getTriangleCount(void) const { return triangles.size() / 3; }

  // return the number of vertices
  inline size_t getPositionCount(void) const { return vertices.size() / 3; }
  // return the number of colors
  inline size_t getColorCount(void) const { return colors.size() / 3; }
  // return the number of uv coordinates
  inline size_t getUvCount(void) const { return uvcoords.size() / 2; }
  // return the number of normals
  inline size_t getNormalCount(void) const { return normals.size() / 3; }
  // return the number of face normals
  inline size_t getFaceNormalCount(void) const {
    return faceNormals.size() / 3;
  }

  // return true if a set of neighbors for a given triangle is found
  inline bool getNeighborTriangles(const size_t idx,
                                   std::set<size_t> &res) const {
    auto iter = perTriangleNeighborTriangles.find(idx);
    if (iter != perTriangleNeighborTriangles.end()) {
      res = iter->second;
      return true;
    }
    return false;
  }

  inline const auto getNeighborTriangles(const size_t idx) const {
    static const std::set<size_t> empty;  // shall be moved mutualized
    auto iter = perTriangleNeighborTriangles.find(idx);
    if (iter != perTriangleNeighborTriangles.end()) {
      return iter->second;
    }
    return empty;
  }

  // return true if a set of neighbors for a given triangle is found
  inline bool getNeighborTrianglesByEdge(const size_t idx,
                                         std::set<size_t> &res) const {
    auto iter = perTriangleNeighborTriangles.find(idx);
    if (iter != perTriangleNeighborTriangles.end()) {
      res = iter->second;
      return true;
    }
    return false;
  }

  inline const auto getNeighborTrianglesByEdge(const size_t idx) const {
    static const std::set<size_t> empty;  // shall be moved mutualized
    auto iter = perTriangleEdgeNeighborTriangles.find(idx);
    if (iter != perTriangleEdgeNeighborTriangles.end()) {
      return iter->second;
    }
    return empty;
  }

  // return true if a set of triangles for a given vertex is found
  inline bool getVertexTriangles(const size_t v, std::set<size_t> &res) const {
    auto iter = perVertexTriangles.find(v);
    if (iter != perVertexTriangles.end()) {
      res = iter->second;
      return true;
    }
    return false;
  }

  // return true if a set of triangles for a given vertex is found
  inline const auto getVertexTriangles(const size_t v) const {
    static const std::set<size_t> empty;
    auto iter = perVertexTriangles.find(v);
    if (iter != perVertexTriangles.end()) {
      return iter->second;
    }
    return empty;
  }

  // return true if a set of triangles for a given vertex is found
  // std::map<size_t, std::set<size_t>> perVertexTriangles;
  inline bool getPerVertexTriangles(std::map<size_t, std::set<size_t>> &res) {
    res = perVertexTriangles;
    return true;
  }
  inline Vec3 fetchPosition(size_t triIdx, size_t vertIdx) const {
    return Vec3(&vertices[triangles[triIdx * 3 + vertIdx] * 3]);
  }

  inline Vec3 fetchPosition(size_t posIdx) const {
    return Vec3(&vertices[posIdx * 3]);
  }

  inline Vec3 fetchNormal(size_t triIdx, size_t vertIdx) const {
    return Vec3(&normals[triangles[triIdx * 3 + vertIdx] * 3]);
  }

  inline Vec3 fetchNormal(size_t idx) const { return Vec3(&normals[idx * 3]); }

  inline Vec3 fetchColor(size_t triIdx, size_t vertIdx) const {
    return Vec3(&colors[triangles[triIdx * 3 + vertIdx] * 3]);
  }

  inline Vec3 fetchColor(size_t idx) const { return Vec3(&colors[idx * 3]); }

  inline Vec2 fetchUv(size_t triIdx, size_t vertIdx) const {
    int index = trianglesuv.empty() ? triangles[triIdx * 3 + vertIdx]
                                    : trianglesuv[triIdx * 3 + vertIdx];
    return Vec2(uvcoords[index * 2], uvcoords[index * 2 + 1]);
  }

  inline Vec2 fetchUv(size_t uvIdx) const {
    return Vec2(uvcoords[uvIdx * 2], uvcoords[uvIdx * 2 + 1]);
  }

  inline Vec3 fetchFaceNormal(size_t triIdx) const {
    return Vec3(&faceNormals[triIdx * 3]);
  }

  inline void fetchTriangleIndices(size_t triIdx, int &i1, int &i2,
                                   int &i3) const {
    i1 = triangles[triIdx * 3 + 0];
    i2 = triangles[triIdx * 3 + 1];
    i3 = triangles[triIdx * 3 + 2];
  }

  inline void fetchTriangleVertices(size_t triIdx, Vec3 &v1, Vec3 &v2,
                                    Vec3 &v3) const {
    v1 = Vec3(&vertices[triangles[triIdx * 3 + 0] * 3]);
    v2 = Vec3(&vertices[triangles[triIdx * 3 + 1] * 3]);
    v3 = Vec3(&vertices[triangles[triIdx * 3 + 2] * 3]);
  }

  inline void fetchTriangleNormals(size_t triIdx, Vec3 &n1, Vec3 &n2,
                                   Vec3 &n3) const {
    n1 = Vec3(&normals[triangles[triIdx * 3 + 0] * 3]);
    n2 = Vec3(&normals[triangles[triIdx * 3 + 1] * 3]);
    n3 = Vec3(&normals[triangles[triIdx * 3 + 2] * 3]);
  }

  inline void fetchTriangleColors(size_t triIdx, Vec3 &c1, Vec3 &c2,
                                  Vec3 &c3) const {
    c1 = Vec3(&colors[triangles[triIdx * 3 + 0] * 3]);
    c2 = Vec3(&colors[triangles[triIdx * 3 + 1] * 3]);
    c3 = Vec3(&colors[triangles[triIdx * 3 + 2] * 3]);
  }

  inline void fetchTriangleUVs(size_t triIdx, Vec2 &uv1, Vec2 &uv2,
                               Vec2 &uv3) const {
    if (!trianglesuv.empty()) {
      uv1 = Vec2(&uvcoords[trianglesuv[triIdx * 3 + 0] * 2]);
      uv2 = Vec2(&uvcoords[trianglesuv[triIdx * 3 + 1] * 2]);
      uv3 = Vec2(&uvcoords[trianglesuv[triIdx * 3 + 2] * 2]);
    } else {
      uv1 = Vec2(&uvcoords[triangles[triIdx * 3 + 0] * 2]);
      uv2 = Vec2(&uvcoords[triangles[triIdx * 3 + 1] * 2]);
      uv3 = Vec2(&uvcoords[triangles[triIdx * 3 + 2] * 2]);
    }
  }

  inline void storePosition(size_t idx, const Vec3 &pos) {
    vertices[idx * 3 + 0] = pos.x;
    vertices[idx * 3 + 1] = pos.y;
    vertices[idx * 3 + 2] = pos.z;
  }

  inline void storeColor(size_t idx, const Vec3 &col) {
    colors[idx * 3 + 0] = col.x;
    colors[idx * 3 + 1] = col.y;
    colors[idx * 3 + 2] = col.z;
  }

  inline void storeNormal(size_t idx, const Vec3 &nrm) {
    normals[idx * 3 + 0] = nrm.x;
    normals[idx * 3 + 1] = nrm.y;
    normals[idx * 3 + 2] = nrm.z;
  }

  inline void storeUv(size_t idx, const Vec2 &uv) {
    uvcoords[idx * 2 + 0] = uv.x;
    uvcoords[idx * 2 + 1] = uv.y;
  }
};

class StarIterator;

class CTMesh {
 public:
  std::vector<DVec3> positions;  // vertex positions (x,y,z)
  std::vector<Vec2> uvcoords;   // vertex uv coordinates (u,v)
  std::vector<Vec3> normals;    // vertex normals (x,y,z)
  std::vector<Vec3> colors;     // vertex colors (r,g,b)
  std::vector<int> ids;         // per triangle face IDs

  std::vector<int> O;  // Opposite table
  std::vector<int> V;  // Vertex indices table
  std::vector<int>
      OTC;  // Opposite table for TexCoord attribs when separate index used
  std::vector<int> TC;  // TexCoord indices table

  // information for deduplication when convertModelToCTMesh called with
  // keepTrackOfVertexDeduplications
  std::map<int, int>
      duplicatesMap;  // associate groups of duplicated points to a unique index
                      // from 0 to numSplitVertices minus 1

 public:
  inline int getPositionCount() const { return (int)positions.size(); }
  inline int getUVCount() const { return (int)uvcoords.size(); }
  inline int getTriangleCount() const { return (int)ntri(); }

  inline int ntri() const { return (int)V.size() / 3; }

  // c.v
  inline int v(const int c) const {
    return (c < 0 || c >= (signed)V.size()) ? -1 : V[c];
  }

  // c.o
  inline int o(const int c) const {
    return (c < 0 || c >= (signed)O.size()) ? -1 : O[c];
  }

  // c.n = 3 ?c.t + (c + 1) mod 3
  inline int n(int c) const {
    return (c < 0) ? -1 : (3 * (c / 3) + (c + 1) % 3);
  }

  // c.p = 3 ?c.t + (c + 2) mod 3
  inline int p(int c) const {
    return (c < 0) ? -1 : (3 * (c / 3) + (c + 2) % 3);
  }

  // c.r = c.n.o
  inline int r(int c) const { return (c < 0) ? -1 : O[n(c)]; }

  // c.l = c.p.o
  inline int l(int c) const { return (c < 0) ? -1 : O[p(c)]; }

  // c.r = c.n.o
  inline int r(int c, int *_O) const { return (c < 0) ? -1 : _O[n(c)]; }

  // c.l = c.p.o
  inline int l(int c, int *_O) const { return (c < 0) ? -1 : _O[p(c)]; }

  // c.t
  inline int t(int c) const { return (c < 0) ? -1 : (c / 3); }

  inline void setV(int c, int v = -1) {
    if (c > -1 && c < (signed)V.size()) V[c] = v;
  }
  inline void setO(int c, int o = -1) {
    if (c > -1 && c < (signed)O.size()) O[c] = o;
  }

  // Check if a vertex is on a boundary
  // return the boundary id or 0
  // supposes that boundaries are marked using negative opposites
  int isOnBoundary(const int c) const {
    const int _c = n(c);
    int b = _c;
    do {  // turn right until we find a negative value
      b = r(b);
      if (b < 0) return b;
    } while (b != _c);

    return 0;
  }

  // Raw ASCII dump of the table
  // first OV table
  // then positions
  /*bool dumpAscii( std::string fileName ) {
    std::ofstream out( fileName );
    if ( !out ) return false;

    for ( auto i = 0; i < V.size() / 3; ++i ) {
      out << V[i * 3 + 0] << " " << V[i * 3 + 1] << " " << V[i * 3 + 2] << " "
  << O[i * 3 + 0] << " " << O[i * 3 + 1]
          << " " << O[i * 3 + 2] << " " << std::endl;
    }
    out << std::endl;
    for ( auto i = 0; i < positions.size(); ++i ) {
      out << positions[i].x << " " << positions[i].y << " " << positions[i].z <<
  " " << std::endl;
    }
    out.close();
    return true;
  }*/

  // a.k.a fill all holes with triangle fans and center mean point
  // after the process there will be no more negative opposits
  // return the number of boundaries that were closed
  int closeBoundaries(std::vector<int> &vertexIndices) {
    const auto nbCorners = V.size();

    for (auto c = 0; c < nbCorners; ++c) {
      // reset boundaries
      if (O[c] < 0) O[c] = -2;
    }

    int nBounds = 0;
    std::vector<int> boundary;
    for (auto c = 0; c < nbCorners; ++c) {
      // means we are on a boundary corner
      if (O[c] == -2) {
        vertexIndices.push_back(closeBoundary(n(c), boundary, nBounds));
        // free mem for next boundary if any
        boundary.clear();
      }
    }

    return nBounds;
  }

  // Goes through the boundary of b (O(b) must be < 0)
  // closes the surface using a new point and a triangle fan
  // return the index of the new vertex
  int closeBoundary(int _b, std::vector<int> &boundary, int &nBounds) {
    const bool hasUv = uvcoords.size();
    const bool hasCol = colors.size();
    const bool hasNrm = normals.size();

    // this processing should be replicate to other attribs having separate
    // index tables
    const bool hasSeparateUvIndex = OTC.size();

    nBounds = nBounds + 1;

    auto b = n(_b);      // goes the next triangle,
    while (r(b) >= 0) {  // goes to right towards the boundary
      b = r(b);
    }

    do {  // starts the boundary encoding

      b = n(b);  // starts from the next triangle
      O[b] = -(nBounds + 2);
      if (hasSeparateUvIndex)
        OTC[b] =
            -(nBounds +
              4);  // and if uv index separate!! -5 on 1st bnd -2/-3/-4 used
      while (r(b) >= 0) {  // skip triangle fan
        b = r(b);          // goes to the rightmost triangle
      }
      boundary.push_back(b);

    } while (r(b) != -(nBounds + 2));  // stops when all the boundary is marked

    // reserve storage for the new triangles
    const auto offset = V.size();
    V.resize(offset + 3 * boundary.size(), -1);
    TC.resize(offset + 3 * boundary.size(),
              -1);  // -1 index as a marker of external boundary
    O.resize(offset + 3 * boundary.size(), -2);
    if (hasSeparateUvIndex)
      OTC.resize(offset + 3 * boundary.size(), -(nBounds + 4));

    // reserve storage for the new vertex
    DVec3 newPos(0.0, 0.0, 0.0);
    DVec2 newUv(0.0, 0.0);
    DVec3 newCol(0.0, 0.0, 0.0);
    DVec3 newNrm(0.0, 0.0, 0.0);
    positions.push_back(Vec3(newPos));
    int newV = (int)(positions.size() - 1);
    if (hasUv) uvcoords.push_back(Vec2(newUv));
    if (hasCol) colors.push_back(Vec3(newCol));
    if (hasNrm) normals.push_back(Vec3(newNrm));

    // int nbVerts = 0;

    for (auto i = 0; i < boundary.size(); ++i) {
      const auto c1 = boundary[i];
      const auto c2 = boundary[(i + 1) % boundary.size()];

      // newPos += positions[V[c1]];  // add the vertex for final mean
      // nbVerts++;
      //  not valid when separte index for tex coords
      // if (hasUv)  newUv  += uvcoords[V[c1]]; // no need to assign dummy
      // values
      if (hasCol) newCol += colors[V[c1]];
      if (hasNrm) newNrm += normals[V[c1]];

      V[offset + i * 3 + 0] = V[c1];  //
      V[offset + i * 3 + 1] = newV;
      V[offset + i * 3 + 2] = V[c2];

      // opposit of C1
      const auto nextC2 = offset + ((i + 1) % boundary.size() * 3 + 2);
      O[offset + i * 3 + 0] = nextC2;
      O[nextC2] = offset + i * 3 + 0;

      // opposit of new vert
      O[offset + i * 3 + 1] = n(c2);
      O[n(c2)] = offset + i * 3 + 1;

      // opposit of C2
      const auto prevC1 = offset + ((i - 1) % boundary.size() * 3);
      O[offset + i * 3 + 2] = prevC1;
      O[prevC1] = offset + i * 3 + 2;
    }

    // positions[newV] = glm::vec3(newPos / glm::dvec3(nbVerts));

    // beware with separate index there
    // if (hasUv)  uvcoords[newV] = glm::vec2(newUv  / glm::dvec2(nbVerts)); //
    // no need to assign dummy values if (hasCol) colors[newV]   =
    // glm::vec3(newCol / glm::dvec3(nbVerts)); if (hasNrm) normals[newV]  =
    // glm::vec3(newNrm / glm::dvec3(nbVerts));

    return newV;
  }

  // for each vertex index store the right most corner in the table
  void computeVertexCorners(std::vector<int> &rightMostCorners) {
    rightMostCorners.resize(positions.size(), -1);
    // first find some start vertex for each vertex
    for (auto c = 0; c < V.size(); ++c) {
      const auto v = V[c];
      if (rightMostCorners[v] == -1) rightMostCorners[v] = c;
    }
    // for each vertex turn to leftmost corner, starting from stored corner
    for (auto v = 0; v < positions.size(); ++v) {
      StarIterator si(*this, rightMostCorners[v]);
      rightMostCorners[v] = si.first();
    }
  }

  // compute for each vertex its valence
  // index of table is vertex and value is degree/valence
  void computeVertexDegrees(const std::vector<int> &rightMostCorners,
                            std::vector<int> &degrees) {
    degrees.resize(positions.size(), 1);
    // for each vertex turn to leftmost corner, starting from stored corner
    for (auto v = 0; v < positions.size(); ++v) {
      StarIterator si(*this, rightMostCorners[v]);
      while (si.next()) degrees[v]++;
    }
  }

  // compute for each degree the set of vertices
  void computeDegreeVertices(const std::vector<int> &degrees,
                             std::map<int, std::vector<int>> &degreesMap) {
    // add each vertex to its degree key
    for (auto v = 0; v < degrees.size(); ++v) {
      degreesMap[degrees[v]].push_back(v);
    }
  }

 public:  // classes
          //  CCW iterator around a given corner
  class StarIterator {
   public:
    StarIterator(const CTMesh &ct, int c) : _ct(ct), _first(-1), _curr(-1) {
      init(c);
    }
    ~StarIterator() {}

    void init(int c) {
      _curr = c;
      do {
        _first = _curr;
        _curr = _ct.p(_ct.l(_curr));
      } while (_curr >= 0 && _curr != c);
      _border = _curr < 0;
      rewind();
    }
    void rewind() {
      _curr = _last = _first;
      _is_first = true;
    }
    bool next() {
      _last = _curr;
      if (!_border || !_is_first) _curr = _ct.n(_ct.r(_curr));
      if (_is_first) {
        _is_first = false;
        return true;
      }
      return _curr >= 0 && _curr != _first;
    }

    bool border() const { return _border; }
    int first() const { return _first; }
    int last() const { return _last; }
    int current() const { return _curr; }
    int corner() const {
      if (_border && _is_first) return first_corner();
      return _ct.p(_curr);
    }
    int vid() const { return _ct.V[corner()]; }
    int opp_corner() const {
      if (_border && _is_first) return _ct.p(_first);
      return _ct.n(_curr);
    }
    int first_corner() const { return _ct.n(_first); }
    int first_vid() const { return _ct.V[first_corner()]; }
    int last_corner() const { return _ct.p(_last); }
    int last_vid() const { return _ct.V[last_corner()]; }

   private:
    const CTMesh &_ct;
    int _first, _curr, _last;  // corners at the center of the star
    bool _border, _is_first;
  };

  // CC iterator around a given corner
  class CwStarIterator {
   public:
    CwStarIterator(const CTMesh &ct, int c) : _ct(ct), _first(-1), _curr(-1) {
      init(c);
    }
    ~CwStarIterator() {}

    void init(int c) {
      _curr = c;
      do {
        _first = _curr;
        _curr = _ct.n(_ct.r(_curr));
      } while (_curr >= 0 && _curr != c);
      _border = _curr < 0;
      rewind();
    }
    void rewind() {
      _curr = _last = _first;
      _is_first = true;
    }
    bool prev() {
      _last = _curr;
      if (!_border || !_is_first) _curr = _ct.p(_ct.l(_curr));
      if (_is_first) {
        _is_first = false;
        return true;
      }
      return _curr >= 0 && _curr != _first;
    }

    bool border() const { return _border; }
    int first() const { return _first; }
    int last() const { return _last; }
    int current() const { return _curr; }
    int corner() const {
      if (_border && _is_first) return first_corner();
      return _ct.n(_curr);
    }
    int vid() const { return _ct.v(corner()); }
    int opp_corner() const {
      if (_border && _is_first) return _ct.n(_first);
      return _ct.p(_curr);
    }
    int first_corner() const { return _ct.p(_first); }
    int first_vid() const { return _ct.v(first_corner()); }
    int last_corner() const { return _ct.n(_last); }
    int last_vid() const { return _ct.v(last_corner()); }

   private:
    const CTMesh &_ct;
    int _first, _curr, _last;  // corners at the center of the star
    bool _border, _is_first;
  };

  class BoundaryIterator {
   public:
    BoundaryIterator(const CTMesh &ct, int c) : _ct(ct), _first(-1), _curr(-1) {
      _curr = _ct.p(c);
      while (_ct.l(_curr) >= 0) _curr = _ct.l(_curr);
      _first = _curr;
    }
    ~BoundaryIterator() {}

    BoundaryIterator &operator++() {
      _curr = _ct.p(_curr);
      while (_ct.l(_curr) >= 0) _curr = _ct.l(_curr);
      return *this;
    }

    bool next() {
      ++(*this);
      return _curr >= 0 && _curr != _first;
    }

    int first() const { return _first; }
    int current() const { return _curr; }

   private:
    const CTMesh &_ct;
    int _first, _curr;
  };

  class CwBoundaryIterator {
   public:
    CwBoundaryIterator(const CTMesh &ct, int c)
        : _ct(ct), _first(-1), _curr(-1) {
      _curr = _ct.n(c);
      while (_ct.r(_curr) >= 0) _curr = _ct.r(_curr);
      _first = _curr;
    }
    ~CwBoundaryIterator() {}

    CwBoundaryIterator &operator--() {
      _curr = _ct.n(_curr);
      while (_ct.r(_curr) >= 0) _curr = _ct.r(_curr);
      return *this;
    }

    bool prev() {
      --(*this);
      return _curr >= 0 && _curr != _first;
    }

    const int first() const { return _first; }
    const int current() const { return _curr; }

   private:
    const CTMesh &_ct;
    int _first, _curr;
  };
};  // CTMesh

class ModelConverter {
 public:
  static bool convertCTMeshToModel(const CTMesh &, Model &);

  static bool convertModelToCTMesh(const Model &, CTMesh &,
                                   bool keepTrackOfVertexDeduplications = true);
};

}  // namespace draco
//-----------------------

class EBConfig {
 public:
  // Entropy Coder name
  enum class ECName {
    DIRAC = 2,
    RANS = 1,
  };

  // name of the prediction mode for positions
  enum class PosPred {
    NONE = 0,   // use global coordinates, no delta
    MPARA = 2,  // use multi- parallelogram rule
  };

  // name of the prediction mode for positions
  enum class UvPred {
    NONE = 0,    // use global coordinates, no delta
    STRETCH = 2  // uv stretch
  };

 public:
  // predictions entropy encoder
  ECName predCoder = ECName::DIRAC;
  // topology entropy encoder
  ECName topoCoder = ECName::DIRAC;
  // position prediction mode
  // PosPred posPred = PosPred::NONE;
  PosPred posPred = PosPred::MPARA;
  // uv coords prediction mode
  UvPred uvPred = UvPred::STRETCH;
  // UvPred uvPred = UvPred::NONE;
  //  Consider input attributes (pos and uv) as integers sotered on the number
  //  opf bits resp. defined by --qp and --qt
  bool intAttr = false;
  // Deduplicate vertices positions added to handle non - manifold meshes on
  // decode(adds related information in the bitstream)
  bool deduplicate = false;
  // flag options
  uint32_t optionFlags = 0;
};

#endif  // DRACO_MESH_MESH_H_

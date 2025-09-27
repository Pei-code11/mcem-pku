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
#ifndef DRACO_COMPRESSION_MESH_MESH_EDGEBREAKER_ENCODER_IMPL_H_
#define DRACO_COMPRESSION_MESH_MESH_EDGEBREAKER_ENCODER_IMPL_H_
#define MAX_COUNT 4
#define MeshType float

#include <unordered_map>

#include "draco/mesh/mesh.h"
#include "draco/core/quantization_utils.h"
#include "draco/compression/attributes/mesh_attribute_indices_encoding_data.h"
#include "draco/compression/config/compression_shared.h"
#include "draco/compression/mesh/mesh_edgebreaker_encoder_impl_interface.h"
#include "draco/compression/mesh/mesh_edgebreaker_shared.h"
#include "draco/compression/mesh/traverser/mesh_traversal_sequencer.h"
#include "draco/core/encoder_buffer.h"
#include "draco/mesh/mesh_attribute_corner_table.h"

namespace draco {

// Class implementing the edgebreaker encoding as described in "3D Compression
// Made Simple: Edgebreaker on a Corner-Table" by Rossignac at al.'01.
// http://www.cc.gatech.edu/~jarek/papers/CornerTableSMI.pdf
template <class TraversalEncoderT>
class MeshEdgebreakerEncoderImpl : public MeshEdgebreakerEncoderImplInterface {
 public:
  MeshEdgebreakerEncoderImpl();
  explicit MeshEdgebreakerEncoderImpl(
      const TraversalEncoderT &traversal_encoder);
  bool Init(MeshEdgebreakerEncoder *encoder) override;

  const MeshAttributeCornerTable *GetAttributeCornerTable(
      int att_id) const override;
  const MeshAttributeIndicesEncodingData *GetAttributeEncodingData(
      int att_id) const override;

  bool GenerateAttributesEncoder(int32_t att_id) override;
  bool EncodeAttributesEncoderIdentifier(int32_t att_encoder_id) override;
  Status EncodeConnectivity() override;

  const CornerTable *GetCornerTable() const override {
    return corner_table_.get();
  }
  bool IsFaceEncoded(FaceIndex fi) const override {
    return visited_faces_[fi.value()];
  }
  MeshEdgebreakerEncoder *GetEncoder() const override { return encoder_; }

 private:
  // Initializes data needed for encoding non-position attributes.
  // Returns false on error.
  bool InitAttributeData();

  // Creates a vertex traversal sequencer for the specified |TraverserT| type.
  template <class TraverserT>
  std::unique_ptr<PointsSequencer> CreateVertexTraversalSequencer(
      MeshAttributeIndicesEncodingData *encoding_data);

  // Finds the configuration of the initial face that starts the traversal.
  // Configurations are determined by location of holes around the init face
  // and they are described in mesh_edgebreaker_shared.h.
  // Returns true if the face configuration is interior and false if it is
  // exterior.
  bool FindInitFaceConfiguration(FaceIndex face_id,
                                 CornerIndex *out_corner_id) const;

  // Encodes the connectivity between vertices.
  bool EncodeConnectivityFromCorner(CornerIndex corner_id);

  // Encodes all vertices of a hole starting at start_corner_id.
  // The vertex associated with the first corner is encoded only if
  // |encode_first_vertex| is true.
  // Returns the number of encoded hole vertices.
  int EncodeHole(CornerIndex start_corner_id, bool encode_first_vertex);

  // Encodes topology split data.
  // Returns nullptr on error.
  bool EncodeSplitData();

  CornerIndex GetRightCorner(CornerIndex corner_id) const;
  CornerIndex GetLeftCorner(CornerIndex corner_id) const;

  bool IsRightFaceVisited(CornerIndex corner_id) const;
  bool IsLeftFaceVisited(CornerIndex corner_id) const;
  bool IsVertexVisited(VertexIndex vert_id) const {
    return visited_vertex_ids_[vert_id.value()];
  }

  // Finds and stores data about all holes in the input mesh.
  bool FindHoles();

  // For faces encoded with symbol TOPOLOGY_S (split), this method returns
  // the encoded symbol id or -1 if the face wasn't encoded by a split symbol.
  int GetSplitSymbolIdOnFace(int face_id) const;

  // Checks whether there is a topology split event on a neighboring face and
  // stores the event data if necessary. For more info about topology split
  // events, see description of TopologySplitEventData in
  // mesh_edgebreaker_shared.h.
  void CheckAndStoreTopologySplitEvent(int src_symbol_id, int src_face_id,
                                       EdgeFaceName src_edge,
                                       int neighbor_face_id);

  // Encodes connectivity of all attributes on a newly traversed face.
  bool EncodeAttributeConnectivitiesOnFace(CornerIndex corner);

  // This function is used to to assign correct encoding order of attributes
  // to unprocessed corners. The encoding order is equal to the order in which
  // the attributes are going to be processed by the decoder and it is necessary
  // for proper prediction of attribute values.
  bool AssignPositionEncodingOrderToAllCorners();

  // This function is used to generate encoding order for all non-position
  // attributes.
  // Returns false when one or more attributes failed to be processed.
  bool GenerateEncodingOrderForAttributes();

  // The main encoder that owns this class.
  MeshEdgebreakerEncoder *encoder_;
  // Mesh that's being encoded.
  const Mesh *mesh_;
  // Corner table stores the mesh face connectivity data.
  std::unique_ptr<CornerTable> corner_table_;
  // Stack used for storing corners that need to be traversed when encoding
  // the connectivity. New corner is added for each initial face and a split
  // symbol, and one corner is removed when the end symbol is reached.
  // Stored as member variable to prevent frequent memory reallocations when
  // handling meshes with lots of disjoint components. Originally, we used
  // recursive functions to handle this behavior, but that can cause stack
  // memory overflow when compressing huge meshes.
  std::vector<CornerIndex> corner_traversal_stack_;
  // Array for marking visited faces.
  std::vector<bool> visited_faces_;

  // Attribute data for position encoding.
  MeshAttributeIndicesEncodingData pos_encoding_data_;

  // Traversal method used for the position attribute.
  MeshTraversalMethod pos_traversal_method_;

  // Array storing corners in the order they were visited during the
  // connectivity encoding (always storing the tip corner of each newly visited
  // face).
  std::vector<CornerIndex> processed_connectivity_corners_;

  // Array for storing visited vertex ids of all input vertices.
  std::vector<bool> visited_vertex_ids_;

  // For each traversal, this array stores the number of visited vertices.
  std::vector<int> vertex_traversal_length_;
  // Array for storing all topology split events encountered during the mesh
  // traversal.
  std::vector<TopologySplitEventData> topology_split_event_data_;
  // Map between face_id and symbol_id. Contains entries only for faces that
  // were encoded with TOPOLOGY_S symbol.
  std::unordered_map<int, int> face_to_split_symbol_map_;

  // Array for marking holes that has been reached during the traversal.
  std::vector<bool> visited_holes_;
  // Array for mapping vertices to hole ids. If a vertex is not on a hole, the
  // stored value is -1.
  std::vector<int> vertex_hole_id_;

  // Id of the last encoded symbol.
  int last_encoded_symbol_id_;

  // The number of encoded split symbols.
  uint32_t num_split_symbols_;

  // Struct holding data used for encoding each non-position attribute.
  struct AttributeData {
    AttributeData() : attribute_index(-1), is_connectivity_used(true) {}
    int attribute_index;
    MeshAttributeCornerTable connectivity_data;
    // Flag that can mark the connectivity_data invalid. In such case the base
    // corner table of the mesh should be used instead.
    bool is_connectivity_used;
    // Data about attribute encoding order.
    MeshAttributeIndicesEncodingData encoding_data;
    // Traversal method used to generate the encoding data for this attribute.
    MeshTraversalMethod traversal_method;
  };
  std::vector<AttributeData> attribute_data_;

  // Array storing mapping between attribute encoder id and attribute data id.
  std::vector<int32_t> attribute_encoder_to_data_id_map_;

  TraversalEncoderT traversal_encoder_;

  // If set, the encoder is going to use the same connectivity for all
  // attributes. This effectively breaks the mesh along all attribute seams.
  // In general, this approach should be much faster compared to encoding each
  // connectivity separately, but the decoded model may contain higher number of
  // duplicate attribute values which may decrease the compression ratio.
  bool use_single_connectivity_;
};

//-----------------------------------------------

class EBEncoder {
 public:
  EBConfig cfg;

  // parameters
  int qp = 12, qt = 11, qn = 7, qc = 8, gshift = 2;
  bool yuv = false;  // not yet implemented

 public:
  virtual ~EBEncoder() = default;

  virtual void encode(const CTMesh& ovTable) = 0;
  // virtual bool save(std::string fileName) = 0;
  // virtual bool serialize(Bitstream& bs) = 0;
  const CTMesh& getOvTable() const { return _ovTable; }
  const CTMesh& getUvCornerTable() const { return _uvCornerTable; }
  const EBConfig& getcfg() const { return cfg; }
  const Vec3& getMinPos() const { return minPos; }
  const Vec3& getMaxPos() const { return maxPos; }
  const Vec3& getMinCol() const { return minCol; }
  const Vec3& getMaxCol() const { return maxCol; }
  const Vec3& getMinNrm() const { return minNrm; }
  const Vec3& getMaxNrm() const { return maxNrm; }
  const Vec2& getMinUv() const { return minUv; }
  const Vec2& getMaxUv() const { return maxUv; }

  int getQp() const { return qp; }
  int getQt() const { return qt; }
  int getQn() const { return qn; }
  int getQc() const { return qc; }
  int getGshift() const { return gshift; }
  bool isYuv() const { return yuv; }


  void setQp(int value) { qp = value; }
  void setQt(int value) { qt = value; }
  void setQn(int value) { qn = value; }
  void setQc(int value) { qc = value; }
  void setGshift(int value) { gshift = value; }
  void setYuv(bool value) { yuv = value; }

 protected:
  // corner table representation of the mesh
  CTMesh _ovTable;        // primary corner table
  CTMesh _uvCornerTable;  // corner table for UV with separate indices

  // bounding boxes generated and used by quantization
  // will be encoded in bitstream in case if quantization is enabled
  DVec3 minPos, maxPos;
  Vec3 minCol, maxCol;
  Vec3 minNrm, maxNrm;
  Vec2 minUv, maxUv;

  // quantizes the CTModel
  // yuv set to true means convert colors to yuv before quantization
  bool quantize(size_t skipLastNb = 0);
};

//-----------------------------------------

class EBBasicEncoder : public EBEncoder {
 public:  // methods
  EBBasicEncoder(){};

  virtual void encode(const CTMesh& ovTable);
  void setQuantizationBits(int pos_bits, int tex_bits) {
    qp = pos_bits;
    qt = tex_bits;
  }
  int getNumOfVertices() const { return numOfVertices; }
  int getNumOfTriangles() const { return numOfTriangles; }

  int getVertexCount() const { return N; }
  int getTriangleCount() const { return T; }
  const std::vector<int>& getM() const { return M; }
  const std::vector<int>& getMGeo() const { return MGeo; }
  const std::vector<int>& getMI() const { return MI; }
  const std::vector<int>& getU() const { return U; }
  const std::vector<int>& getUF() const { return UF; }
  const std::vector<int>& getMC() const { return MC; }

  int getCcCount() const { return ccCount; }
  const std::vector<int>& getCornerVisited() const { return CornerVisited; }
  const std::vector<int>& getVertexToModeS() const { return VertexToModeS; }
  const std::vector<int>& getFirstVisitedCorner() const {
    return FirstVisitedCorner;
  }
  const std::vector<std::vector<int>>& getVertexToCorner() const {
    return VertexToCorner;
  }

  const std::vector<char>& getOClers() const { return oClers; }
  const std::vector<int>& getOHandles() const { return oHandles; }
  const std::vector<int>& getOHandleSizes() const { return oHandleSizes; }
  const std::vector<DVec3>& getOVertices() const { return oVertices; }
  const std::vector<Vec2>& getOUVCoords() const { return oUVCoords; }
  const std::vector<DVec3>& getSVertices() const { return sVertices; }
  const std::vector<Vec2>& getSUVCoords() const { return sUVCoords; }
  const std::vector<int>& getOFids() const { return oFids; }
  const std::vector<int>& getONotPredictedFaceId() const {
    return oNotPredictedFaceId;
  }
  const std::vector<bool>& getOFidsIdIsDifferent() const {
    return oFidsIdIsDifferent;
  }
  const std::vector<bool>& getOFaceIdIsRight() const { return oFaceIdIsRight; }
  const std::vector<bool>& getOFaceIdIsLeft() const { return oFaceIdIsLeft; }
  const std::vector<bool>& getOFaceIdIsFacing() const {
    return oFaceIdIsFacing;
  }
  int getPrevFaceId() const { return prevFaceId; }
  const std::vector<int>& getMarkingS() const { return MarkingS; }
  const std::vector<int>& getOrderS() const { return OrderS; }
  const std::vector<int>& getOrderBoundary() const { return OrderBoundary; }

  const std::vector<int>& getODummies() const { return oDummies; }
  const std::vector<bool>& getOrientations() const { return orientations; }
  const std::vector<int>& getProcessedCorners() const {
    return processedCorners;
  }
  const std::vector<int>& getCcStartCorners() const { return ccStartCorners; }
  const std::vector<int>& getCcProcessedEndIdx() const {
    return ccProcessedEndIdx;
  }
  const std::vector<int>& getReconstructUV() const { return reconstructUV; }
  const std::vector<std::vector<int>>& getGeoToUV() const { return GeoToUV; }
  const std::vector<int>& getUVvertices() const { return UVvertices; }
  const std::vector<bool>& getMarkCorners() const { return markCorners; }
  bool getFlag() const { return flag; }
  int getMc() const { return mc; }
  int getCountnotC() const { return countnotC; }

  const std::vector<int>& getODuplicateSplitVertexIdx() const {
    return oDuplicateSplitVertexIdx;
  }
  const std::vector<bool>& getODuplicatesOnStart() const {
    return oDuplicatesOnStart;
  }
  const std::set<int>& getProcessedDupIdx() const { return processedDupIdx; }
  const std::vector<bool>& getIsVertexDup() const { return isVertexDup; }
  int getPosSkipDup() const { return posSkipDup; }

  void setFlag(bool value) { flag = value; }
  void setMc(int value) { mc = value; }
  void setCountnotC(int value) { countnotC = value; }

 private:
  // Internal options

  // preprocessing data
  std::vector<int> dummyVertices;

  // Variables for storing Input OVTable and geometry

  std::vector<Vec3> G_est;  // Input Geometry estimates

  int numOfVertices = 0;
  int numOfTriangles = 0;
  int numOfUVCoords = 0;

  // Compression variables
  int N;                  // vertex count
  int T;                  // triangles count
  std::vector<int> M;     // Vertex marking array
  std::vector<int> MGeo;  // Geometry connectivity marking array

  std::vector<int> MI;  // Vertex indexing (use the marking with beyond 0/1)
  std::vector<int> U;   // Triangles marking array
  std::vector<int>
      UF;  // Triangles marking array for FaceID encoding (could reuse U)
  std::vector<int> MC;  // Corners marking array

  int ccCount = 0;  // index of current CC, number of CCs at the end
  std::vector<int> CornerVisited;  // Traverse order of all corners
  std::vector<int> VertexToModeS;
  std::vector<int>
      FirstVisitedCorner;  // The first accessed corner of each vertex
  std::vector<std::vector<int>>
      VertexToCorner;  // The correspondence between vertex and corners

  // EB output data storage before Arithmetic Coding
  std::vector<char> oClers;
  std::vector<int> oHandles;      // handle corners array
  std::vector<int> oHandleSizes;  // handle corners non null array sizes
  std::vector<DVec3> oVertices;    // contains positions or deltas
  std::vector<Vec2> oUVCoords;    // contains positions or deltas
  std::vector<DVec3>
      sVertices;  // contains positions of start or dummy positions
  std::vector<Vec2>
      sUVCoords;           // contains positions or start or dummy uv coords
  std::vector<int> oFids;  // contains the face id sequence
  std::vector<int>
      oNotPredictedFaceId;  // contains non predicted face id sequence
  std::vector<bool>
      oFidsIdIsDifferent;  // contains face id Difference boolean sequence
  std::vector<bool>
      oFaceIdIsRight;  // contains face id Right prediction boolean sequence
  std::vector<bool>
      oFaceIdIsLeft;  // contains face id Left prediction boolean sequence
  std::vector<bool>
      oFaceIdIsFacing;  // contains face id Facing prediction boolean sequence
  int prevFaceId = -1;  // contains the previously travered face id value
  std::vector<int> MarkingS;  // contains rotation frequency
  std::vector<int> OrderS;    // contains sector number
  std::vector<int> OrderBoundary;

  std::vector<int> oDummies;  // indices of artificially inserted vertices
  std::vector<bool> orientations;
  std::vector<int> processedCorners;  // processed corners
  std::vector<int>
      ccStartCorners;  // CC stat corners in their order of visit by edgebreaker
  std::vector<int> ccProcessedEndIdx;  // end index of processedCorner per CC,
                                       // in their order of visit by edgebreaker

  std::vector<int> reconstructUV;
  std::vector<std::vector<int>> GeoToUV;
  std::vector<int> UVvertices;
  std::vector<bool> markCorners;  // UV corner marking array
  bool flag = 0; 
  int mc = 0; 
  int countnotC = 0;

  std::vector<int>
      oDuplicateSplitVertexIdx;  // from which unique split vertex is the
                                 // duplicated point originating added
  std::vector<bool>
      oDuplicatesOnStart;  // are duplicates inserted as the first 2 vertices of
                           // the first triangle of a connected component
  std::set<int> processedDupIdx;
  std::vector<bool> isVertexDup;
  int posSkipDup = 0;  // number of duplicates for which position is not
                       // predicted - nb added vertices in the end

  // start compression for corner c
  void startCompression(int c);
  // compress the CC
  void CompressRec(int c);
  void FindVertex(int c);
  void FindCorner(int c, bool isR);
  bool CheckHandle(const int c, bool isR);
  void MarkVisitedCorners(const int c, const int T);
  // encodes attributes of corner c, only those using main index table
  void encodeMainIndexAttributes(const int c, const int v);
  // encodes all the attributes that uses a separate index table, of all the
  // corners
  void encodeSeparateIndexAttributes(void);
  // encodes the per face attributes
  void encodePerFaceAttributes(void);

  void posEncodeWithPrediction(const int c, const int v);
  // use min stretch to predict uv
  void predictUV(const int c, Vec2& predUV, DVec2& firstpredUV,
                 const std::vector<int>& indices, bool predWithDummies,
                 bool first, bool prevIsDummy = false);
  // encode Uv using main index
  void uvEncodeWithPrediction(const int c, const int v);
  // encode Uv using separate index
  void uvSepEncodeWithPrediction(const int c);

  void EncodeVertex(int cur_corner, bool& flag, int mc, int& countnotC,
                    bool isC, bool isEnd);
  void EncodeUVperVertex(const int c);
  void UVseams(std::vector<int>& encodeCorner);

  // helper function
  inline bool isVertexDummy(const int v) {
    return ((dummyVertices.size() > 0) && (v >= dummyVertices[0]));
  }
  inline bool isCornerVertexDummy(const int c) {
    return isVertexDummy(_ovTable.V[c]);
  }

  inline bool isCornerFaceDummy(const int c) {
    return isVertexDummy(_ovTable.V[c]) ||
           isVertexDummy(_ovTable.V[_ovTable.n(c)]) ||
           isVertexDummy(_ovTable.V[_ovTable.p(c)]);
  }
};

// quantize the attributes of the OV table
inline bool EBEncoder::quantize(size_t skipLastNb) {
  // quantize position
  auto& positions = _ovTable.positions;
  if (!positions.empty() && qp >= 7) {
    // always called with skipLastNb dummy valued added at the end of the
    // positions vector
    Geometry::computeBBox(positions, minPos, maxPos,
                          positions.size() - skipLastNb);

    const int32_t maxPositionQuantizedValue =
        (1u << static_cast<uint32_t>(qp)) - 1;
    const Vec3 diag = maxPos - minPos;
    const double range = std::max(std::max(diag.x, diag.y), diag.z);
    double scale = (double)range / maxPositionQuantizedValue;

    for (size_t i = 0; i < positions.size(); i++) {
      Vec3 pos = floor((DVec3(positions[i] - minPos) / scale) + 0.5);
      positions[i] = pos;
    }
  }

  // quantize UV coordinates
  auto& uvcoords = _ovTable.uvcoords;
  if (!uvcoords.empty() && qt >= 7) {
    // always called with skipLastNb dummy valued added at the end of the
    // uvcoords vector
    Geometry::computeBBox(uvcoords, minUv, maxUv, uvcoords.size() - skipLastNb);

    const int32_t maxUVcoordQuantizedValue =
        (1u << static_cast<uint32_t>(qt)) - 1;
    const Vec2 diag = maxUv - minUv;
    const double range = std::max(diag.x, diag.y);
    double scale = (double)range / maxUVcoordQuantizedValue;

    for (size_t i = 0; i < uvcoords.size(); i++) {
      Vec2 uv = floor((DVec2(uvcoords[i] - minUv) / scale) + 0.5);
      uvcoords[i] = uv;
    }
  }

  // quantize normals
  // shall not be performed this way
  // rather use octahedron mechanism
  auto& normals = _ovTable.normals;
  if (!normals.empty() && qn >= 7) {
    Geometry::computeBBox(normals, minNrm, maxNrm);

    const int32_t maxNormalQuantizedValue =
        (1u << static_cast<uint32_t>(qn)) - 1;
    const Vec3 diag = maxNrm - minNrm;
    const double range = std::max(std::max(diag.x, diag.y), diag.z);
    double scale = (double)range / maxNormalQuantizedValue;

    for (size_t i = 0; i < normals.size(); i++) {
      Vec3 nrm = floor((DVec3(normals[i] - minNrm) / scale) + 0.5);
      normals[i] = nrm;
    }
  }
  // quantize colors
  // also convert to yuv space
  // TODO

  return true;
}

}  // namespace draco

#endif  // DRACO_COMPRESSION_MESH_MESH_EDGEBREAKER_ENCODER_IMPL_H_

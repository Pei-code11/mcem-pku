#pragma once
/* The copyright in this software is being made available under the BSD
 * License, included below. This software may be subject to other third party
 * and contributor rights, including patent rights, and no such rights are
 * granted under this license.
 *
 * Copyright (c) 2019-2033, Audio Video coding Standard Workgroup of China
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  * Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *  * Neither the name of Audio Video coding Standard Workgroup of China
 *    nor the names of its contributors maybe used to endorse or promote
 * products derived from this software without specific prior written
 * permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "comBitStream.h"
#include "draco/compression/mesh/mesh_edgebreaker_decoder_impl.h"
#include "comRom.h"
#define DBL_EPSILON      2.2204460492503131e-016

using namespace draco;
///< \in TLibCommon \{

/**
 * Class TComBacCore
 * entropy encoder engine
 */

#if defined(_MSC_VER)
#pragma warning(disable : 4324) /* disable warning C4324: 由于 \
                                   __declspec(align())，结构被填充 */
#define DECLARE_ALIGNED(var, n) __declspec(align(n)) var
#else
#define DECLARE_ALIGNED(var, n) var __attribute__((aligned(n)))
#endif
#define ALIGN32(var) DECLARE_ALIGNED(var, 32)
#define ALIGN16(var) DECLARE_ALIGNED(var, 16)

class aec_t {
public:
  ALIGN16(uint8_t* p_start); /* actual buffer for written bytes */
  /* bitstream */
  uint8_t* p;                   /* pointer to byte written currently */
  uint8_t* p_end;               /* end of actual buffer for written bytes */
  uint32_t reg_flush_bits;      /* register: flushing bits (not written into byte
                              buffer) */
  uint32_t num_left_flush_bits; /* number of bits in \ref{reg_flush_bits} could
                                   be used */

  /* AEC codec */
  uint32_t i_low;            /* low */
  uint32_t i_t1;             /* t1 */
  uint32_t i_bits_to_follow; /* current bit counter to follow */

  /* geometry context */
  geom_ctx_set_t* p_geometry_ctx_set; /* can reference other aec_t object */
  geom_ctx_set_t geometry_ctx_set;    /* context models for AEC (current object) */

  /*decoder*/
  ALIGN32(uint8_t* p_buffer);
  uint64_t i_byte_buf;
  int i_byte_pos;
  int i_bytes;
  int8_t i_bits_to_go;
  uint8_t b_bit_error; /* bit error in stream */
  uint8_t b_val_bound;
  uint8_t b_val_domain;  // is value in R domain 1 is R domain 0 is LG domain
  uint32_t i_s1;
  uint32_t i_value_s;
  uint32_t i_value_t;

   /* context */
  geom_ctx_set_t geometry_syn_ctx; /* context models for AEC (current object) */

public:
  void init() {
    p_start = p = p_end = nullptr;
    p_buffer = nullptr;
  }

};  ///< END CLASS TComBacCore

///< \{

class EBDecoderBase {
public:  // methods
    EBConfig cfg;

    EBDecoderBase() {};

    virtual ~EBDecoderBase() {};

    // stream will be close by caller
    virtual bool load(std::ifstream& in) {
        std::cout << "Error: decoder load method is not implemented" << std::endl;
        return false;
    }

    virtual bool decode(Model& output) = 0;

protected:
    // corner table representation of the mesh
    CTMesh _ovTable;
    CTMesh _uvCornerTable;  // corner table for UV with separate indices

    // Decompression variables, -1 means attr disabled
    int qp = 0, qt = 0, qc = 0, qn = 0;
    Vec3 minPos, maxPos;
    Vec3 minCol, maxCol;
    Vec3 minNrm, maxNrm;
    Vec2 minUv, maxUv;
    bool hasSeparateUvIndex = false;
    ;
    bool hasFID = false;
    ;

    // dequantizes the CTModel
    bool dequantize();
};

class EBDecoder {
public:  // methods
    EBDecoder() {};

    // bool unserialize(std::vector<char> &bs);
    // bool decode(Model& output);

private:
    EBDecoderBase* eb = 0;
};

//----------------------------
class EBBasicDecoder : public EBDecoderBase {
public:
    EBBasicDecoder() {};

    //virtual bool load(const CTMesh& ovTable);
    // virtual bool unserialize(std::vector<char> &bitstream);
     bool unserialized(Bitstream& bs);
    virtual bool decode(Model& output);

private:
    //void initClersTable();

    // EB loaded data
    std::vector<char> iClers;
    std::vector<int> iHandles;  // handle corners array
    std::vector<int>
        iHandleSizes;  // handle corners array, handles count for each CC
    std::vector<DVec3> iVertices;  // contains values or deltas
    std::vector<Vec2> iUVCoords;  // contains values or deltas
    std::vector<DVec3>
        sVertices;  // contains positions of start or dummy positions
    std::vector<Vec2>
        sUVCoords;  // contains positions or start or dummy uv coords
    std::vector<int> iDummyVertices;  //
    std::vector<bool> iOrientations;  //
    std::vector<int> UVvertices;

    int uvPos = 0;
    std::vector<std::vector<int>> GeoToUV_;
    std::vector<int> MarkingS;  // contains rotation frequency
    std::vector<int> VertexToModeS_;
    std::vector<int> OrderS;
    std::vector<int> OrderBoundary;
    std::vector<std::vector<int>>
        VertexToCorner_;  // The correspondence between vertex and corners

    std::vector<int>
        iNotPredictedFaceId;  // contains non predicted face id sequence
    std::vector<bool>
        iFaceIdIsRight;  // contains face id Right prediction boolean sequence
    std::vector<bool>
        iFaceIdIsLeft;  // contains face id Left prediction boolean sequence
    std::vector<bool>
        iFaceIdIsFacing;  // contains face id Facing prediction boolean sequence
    std::vector<bool>
        iFidsIdIsDifferent;  // contains face id Difference boolean sequence
    std::vector<int> UF;
    int curFidNotPredicted = 0;
    int curFidIsRight = 0;
    int curFidIsLeft = 0;
    int curFidIsFacing = 0;
    int curFidIsDifferent = 0;
    int prevFid = -1;
    int MarkingSCount = 0;
    int OrderSCount = 0;
    int OrderBoundaryCount = 0;

    // used for vertex deduplication
    // from which unique split vertex is the duplicated
    // point originating added duplicateCornerIdx
    std::vector<int> iDuplicateSplitVertexIdx;
    // associates a unique duplicate index with a vertex index on
    // first occurence of the duplicate - used to replace indices - could be
    // vector
    std::map<int, int> processedDupIdx;
    // per connected component list of corners for which indexing
    // has to be fixed and the corresponding fixed vertex index
    std::vector<std::pair<int, int>> perCCduplicates;
    std::vector<bool> isVertexDup;  // per vertex duplicated status
    int Vcur = 0;                   // current decoded vertex count
    int Dcur = 0;                   // current duplicate index
    int numSplitVert =
        0;  // number of unique split vertex which have bee duplicated
    int numAddedDupVert = 0;  // number of added vertex after deduplication

    std::vector<int> processedCorners;  // processed corners
    std::vector<int> ccStartCorners;  // start corner for each connected component
    std::vector<int> reconstructUV;

    int numOfTriangles;  // deduced from clers table
    int numOfVertices;   // deduced from vertices table
    int numOfUVCoords;   // deduced from uv coords table

    // Decompression variables
    int T = 0;             // symbols count
    int N = 0;             // vertices count
    int NTC = 0;           // uvcoords count
    int A = 0;             // handles count
    std::vector<int> _M;   // Vertex marking array
    std::vector<int> _U;   // Triangles marking array
    std::vector<int> _D;   // Dummy marking array
    std::vector<int> _MC;  // uv coords marking array TO RENAME
    int startCorner;    // first corner index of the current connected component
    int startVertex;    // first vertex index of the current connected component
    int startUVCoord;   // first uvcoord index of the current connected component
    int startSymbol;    // first symbol index of the current connected component
    int startTriangle;  // first triangle index of the current connected component
    int startHandle;    // first handle index of the current connected component
    int ccCount;        // the current connected component
    int orientationIdx = 0;  // the current orientation index
    int seamsIdx = 0;        // the current seams index
    int posSvalueIdx = 0;    // the next start position index
    int uvSvalueIdx = 0;     // the next start uv index
    int posSkipNum = 0;      // the current number of skipped dummies
    int posSkipDup = 0;      // the current number of skipped dummies
    int uvSkipNum = 0;       // the current number of skipped dummies

    bool flag = 0;
    int mc = 0;
    int mN = 0;
    int countnotC = 0;
    int uvCount = 0;
    int newVertexIdx = 0;

    // Decompression methods
    void initDecompression();
    void startDecompression();
    bool CheckHandle(int c, bool isR);
    void Zip(int c, bool isR, bool isE);
    void ZipS(int c);
    void MarkVisitedCorners(const int c, const int T);
    void DecompressRec(int c);
    void DecodeVertex(int cur_corner, bool& flag, int mc, int mN, int& countnotC,
        bool isC, bool isEnd);
    void DecodeUVperVertex(int c, int& uvIdx);
    void ReconstructUVConnectivity(std::vector<int>& decodeCorner);

    void decodeMainIndexAttributes(int c, int v);
    void decodeSeparateIndexAttributes(void);
    void decodePerFaceAttributes(void);
    void posDecodeWithPrediction(int c, int v);
    // use min stretch to predict uv
    void predictUV(const int   c,
        Vec2& predUV,
        DVec2& firstpredUV,
        const int* indices,
        const int   v,
        bool        predWithDummies,
        bool        first,
        bool        prevIsDummy = false);
    // decode Uv using main index
    void uvDecodeWithPrediction(int c, int v);
    // decode Uv using separate index
    void uvSepDecodeWithPrediction(int c, int uvIdx);

    // recreate holes, optionaly finalize de-duplicates, and build final mesh to
    // output
    void postProcess(Model& decoded);
    void postReindex();
    // helper function, D must be initialized
    inline bool isVertexDummy(const int v) {
        auto D = &(_D.data()[startVertex]);
        return D[v];
    }

    inline bool isCornerVertexDummy(const int c) {
        auto V = &(_ovTable.V.data()[startCorner]);
        return isVertexDummy(V[c]);
    }
};



class VertexTraverser {

protected:
    const CTMesh* _ov;

private:
    std::vector<bool> _isFaceVisited;
    std::vector<bool> _isVertexVisited;

public:
    VertexTraverser(void) : _ov(0) {}

    virtual void init(CTMesh* ov, int N, int T) {
        _ov = ov;
        _isFaceVisited.assign(T, false);
        _isVertexVisited.assign(N, false);
    }

    inline bool isFaceVisited(int faceId) const {
        if (faceId < 0) {
            return true;
        }
        return _isFaceVisited[faceId];
    }

    inline bool isCornerFaceVisited(int cornerId) const {
        if (cornerId < 0) {
            return true;
        }
        return _isFaceVisited[_ov->t(cornerId)];
    }

    inline void setFaceVisited(int faceId) {
        _isFaceVisited[faceId] = true;
    }
    inline void setCornerFaceVisited(int cornerId) {
        _isFaceVisited[_ov->t(cornerId)] = true;
    }

    inline bool isVertexVisited(int vertId) const {
        return _isVertexVisited[vertId];
    }
    inline void setVertexVisited(int vert_id) {
        _isVertexVisited[vert_id] = true;
    }

};

class PredictionVertexTraverser :
    public VertexTraverser {

public:

    // list of visited corners covering the vertex chain
    // filled by the traverse method
    std::vector<int> visitedCorners;

    PredictionVertexTraverser(void) {}

    virtual void init(CTMesh* ov, int N, int T) {
        VertexTraverser::init(ov, N, T);
        // here we shall not use ov->getPositionCount() since it is not 
        // valid under some conditions (when using CTs for separate index tables)
        _predictionDegree.assign(N, 0);
    }

    // shifted version of the traversal
    // default to 0 to use non shifted version
    bool traverse(int cornerId, int cornerShift = 0) {

        if (this->isCornerFaceVisited(cornerId)) {
            return true;  // Already traversed.
        }

        // Traversal starts from the |corner_id|. It's going to follow either the
        // right or the left neighboring faces to |corner_id| based on their
        // prediction degree.
        _traversalStacks[0].push_back(cornerId);

        _bestPriority = 0;
        // For the first face, check the remaining corners as they may not be
        // processed yet.
        const int next_vert = _ov->v(cornerShift + _ov->n(cornerId));
        const int prev_vert = _ov->v(cornerShift + _ov->p(cornerId));
        const int tip_vertex = _ov->v(cornerShift + cornerId);

        if (next_vert < 0 || prev_vert < 0) {
            return false;
        }
        // corer-id pushed first to fit basicEncoder 
        if (!isVertexVisited(tip_vertex)) {
            setVertexVisited(tip_vertex);
            visitedCorners.push_back(cornerId);
        }
        if (!isVertexVisited(next_vert)) {
            setVertexVisited(next_vert);
            visitedCorners.push_back(_ov->n(cornerId));
        }
        if (!isVertexVisited(prev_vert)) {
            setVertexVisited(prev_vert);
            visitedCorners.push_back(_ov->p(cornerId));
        }


        // Start the actual traversal.
        while ((cornerId = popNextCornerToTraverse()) != -1) {
            int face_id = _ov->t(cornerId);
            // Make sure the face hasn't been visited yet.
            if (this->isFaceVisited(face_id)) {
                // This face has been already traversed.
                continue;
            }

            while (true) {
                face_id = _ov->t(cornerId);
                this->setFaceVisited(face_id);

                // If the newly reached vertex hasn't been visited, 
                const int vert_id = _ov->v(cornerShift + cornerId);
                if (!this->isVertexVisited(vert_id)) {
                    this->setVertexVisited(vert_id);
                    visitedCorners.push_back(cornerId);
                }

                // Check whether we can traverse to the right and left neighboring
                // faces.
                const int right_corner_id = _ov->r(cornerId + cornerShift);
                const int left_corner_id = _ov->l(cornerId + cornerShift);
                const int right_face_id = _ov->t(right_corner_id);
                const int left_face_id = _ov->t(left_corner_id);

                const bool is_right_face_visited = this->isFaceVisited(right_face_id);
                const bool is_left_face_visited = this->isFaceVisited(left_face_id);

                if (!is_left_face_visited) {
                    // We can go to the left face.
                    const int priority = ComputePriority(cornerShift + left_corner_id);
                    if (is_right_face_visited && priority <= _bestPriority) {
                        // Right face has been already visited and the priority is equal or
                        // better than the best priority. We are sure that the left face
                        // would be traversed next so there is no need to put it onto the
                        // stack.
                        cornerId = left_corner_id;
                        continue;
                    }
                    else {
                        AddCornerToTraversalStack(left_corner_id, priority);
                    }
                }
                if (!is_right_face_visited) {
                    // Go to the right face.
                    const int priority = ComputePriority(cornerShift + right_corner_id);
                    if (priority <= _bestPriority) {
                        // We are sure that the right face would be traversed next so there
                        // is no need to put it onto the stack.
                        cornerId = right_corner_id;
                        continue;
                    }
                    else {
                        AddCornerToTraversalStack(right_corner_id, priority);
                    }
                }

                // Couldn't proceed directly to the next corner
                break;
            }
        }
        return true;
    }

private:
    // Retrieves the next available corner (edge) to traverse. Edges are processed
    // based on their priorities.
    // Returns kInvalidCornerIndex when there is no edge available.
    int popNextCornerToTraverse() {
        for (int i = _bestPriority; i < kMaxPriority; ++i) {
            if (!_traversalStacks[i].empty()) {
                const int ret = _traversalStacks[i].back();
                _traversalStacks[i].pop_back();
                _bestPriority = i;
                return ret;
            }
        }
        return -1;
    }

    inline void AddCornerToTraversalStack(int ci, int priority) {
        _traversalStacks[priority].push_back(ci);
        // Make sure that the best available priority is up to date.
        if (priority < _bestPriority) {
            _bestPriority = priority;
        }
    }

    // Returns the priority of traversing edge leading to |corner_id|.
    inline int ComputePriority(int corner_id) {
        const int v_tip = _ov->v(corner_id);
        // Priority 0 when traversing to already visited vertices.
        int priority = 0;
        if (!this->isVertexVisited(v_tip)) {
            const int degree = ++_predictionDegree[v_tip];
            // Priority 1 when prediction degree > 1, otherwise 2.
            priority = (degree > 1 ? 1 : 2);
        }
        // Clamp the priority to the maximum number of buckets.
        if (priority >= kMaxPriority) {
            priority = kMaxPriority - 1;
        }
        return priority;
    }

    // For efficiency reasons, the priority traversal is implemented using buckets
    // where each buckets represent a stack of available corners for a given
    // priority. Corners with the highest priority are always processed first.
    static constexpr int kMaxPriority = 3;
    std::vector<int> _traversalStacks[kMaxPriority];

    // Keep the track of the best available priority to improve the performance
    // of PopNextCornerToTraverse() method.
    int _bestPriority;

    // Prediction degree available for each vertex.
    std::vector<int> _predictionDegree;

};



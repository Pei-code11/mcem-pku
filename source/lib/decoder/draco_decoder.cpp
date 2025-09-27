#pragma once
#include "draco/compression/decode.h"
#include "draco/compression/mesh/mesh_edgebreaker_decoder_impl.h"
#include "draco/core/cycle_timer.h"
#include "draco/io/file_utils.h"
#include "draco/io/obj_encoder.h"
#include "draco/io/parser_utils.h"
#include "draco/io/ply_encoder.h"
#include "draco/io/stl_encoder.h"
#include "comBacCore.h"
#include "decoder.hpp"
#include "draco/mesh/mesh.h"
using namespace draco;
template<typename T>
void
convert(draco::Mesh const& meshDraco, TriMesh<T>& meshSrc) {
	const auto* xyzAtt = meshDraco.GetNamedAttribute(draco::GeometryAttribute::POSITION);
	const auto* uvAtt = meshDraco.GetNamedAttribute(draco::GeometryAttribute::TEX_COORD);
	const auto* normalAtt = meshDraco.GetNamedAttribute(draco::GeometryAttribute::NORMAL);

	if (xyzAtt) {
		for (draco::AttributeValueIndex i(0); i < static_cast<uint32_t>(xyzAtt->size()); ++i) {
			Vector3D<int64_t> xyz;
			if (!xyzAtt->ConvertValue<int64_t, 3>(i, xyz.data())) { return; }
			meshSrc.XYZ.push_back(xyz);
		}
	}
	if (uvAtt) {
		for (draco::AttributeValueIndex i(0); i < static_cast<uint32_t>(uvAtt->size()); ++i) {
			Vector2D<int64_t> uv;
			if (!uvAtt->ConvertValue<int64_t, 2>(i, uv.data())) { return; }
			meshSrc.UV.push_back(uv);
		}
	}
	if (normalAtt) {
		for (draco::AttributeValueIndex i(0); i < static_cast<uint32_t>(normalAtt->size()); ++i) {
			Vector3D<int64_t> normal;
			if (!normalAtt->ConvertValue<int64_t, 3>(i, normal.data())) { return; }
			meshSrc.Normal.push_back(normal);
		}
	}

	for (draco::FaceIndex f(0); f < meshDraco.num_faces(); ++f) {
		const auto& face = meshDraco.face(f);
		uint32_t    i = xyzAtt->mapped_index(face[0]).value();
		uint32_t    j = xyzAtt->mapped_index(face[1]).value();
		uint32_t    k = xyzAtt->mapped_index(face[2]).value();
		meshSrc.FaceXYZ.emplace_back(i, j, k);
		if (uvAtt && uvAtt->size() > 0) {
			i = uvAtt->mapped_index(face[0]).value();
			j = uvAtt->mapped_index(face[1]).value();
			k = uvAtt->mapped_index(face[2]).value();
			meshSrc.FaceUV.emplace_back(i, j, k);
		}
		if (normalAtt && normalAtt->size() > 0) {
			i = normalAtt->mapped_index(face[0]).value();
			j = normalAtt->mapped_index(face[1]).value();
			k = normalAtt->mapped_index(face[2]).value();
			meshSrc.FaceNormal.emplace_back(i, j, k);
		}
	}
}

void convertOptimizedBackde(const draco::Model& meshDracoOpt, TriMesh<MeshType>& meshDst) {
    meshDst.clear();

    const size_t vertexCount = meshDracoOpt.vertices.size() / 3;
    const size_t faceCount = meshDracoOpt.triangles.size() / 3;

    meshDst.XYZ.resize(vertexCount);
    for (size_t i = 0; i < vertexCount; ++i) {
        meshDst.XYZ[i][0] = meshDracoOpt.vertices[i * 3 + 0];
        meshDst.XYZ[i][1] = meshDracoOpt.vertices[i * 3 + 1];
        meshDst.XYZ[i][2] = meshDracoOpt.vertices[i * 3 + 2];
    }

    meshDst.FaceXYZ.resize(faceCount);
    for (size_t i = 0; i < faceCount; ++i) {
        meshDst.FaceXYZ[i][0] = meshDracoOpt.triangles[i * 3 + 0];
        meshDst.FaceXYZ[i][1] = meshDracoOpt.triangles[i * 3 + 1];
        meshDst.FaceXYZ[i][2] = meshDracoOpt.triangles[i * 3 + 2];
    }

    if (!meshDracoOpt.trianglesuv.empty()) {
        meshDst.FaceUV.resize(faceCount);
        for (size_t i = 0; i < faceCount; i++) {
            meshDst.FaceUV[i][0] = meshDracoOpt.trianglesuv[i * 3 + 0];
            meshDst.FaceUV[i][1] = meshDracoOpt.trianglesuv[i * 3 + 1];
            meshDst.FaceUV[i][2] = meshDracoOpt.trianglesuv[i * 3 + 2];
        }
    }
    else if (!meshDracoOpt.uvcoords.empty()) {
        meshDst.FaceUV.resize(faceCount);
        for (size_t i = 0; i < faceCount; i++) {
            meshDst.FaceUV[i][0] = meshDst.FaceXYZ[i][0];
            meshDst.FaceUV[i][1] = meshDst.FaceXYZ[i][1];
            meshDst.FaceUV[i][2] = meshDst.FaceXYZ[i][2];
        }
    }

    if (!meshDracoOpt.uvcoords.empty()) {
        const size_t uvCount = meshDracoOpt.uvcoords.size() / 2;
        meshDst.UV.resize(uvCount);
        for (size_t i = 0; i < uvCount; ++i) {
            meshDst.UV[i][0] = meshDracoOpt.uvcoords[i * 2 + 0];
            meshDst.UV[i][1] = meshDracoOpt.uvcoords[i * 2 + 1];
        }

    }
    if (!meshDracoOpt.trianglesuv.empty()) {
        meshDst.FaceUV.resize(faceCount);
        for (size_t i = 0; i < faceCount; ++i) {
            meshDst.FaceUV[i][0] = meshDracoOpt.trianglesuv[i * 3 + 0];
            meshDst.FaceUV[i][1] = meshDracoOpt.trianglesuv[i * 3 + 1];
            meshDst.FaceUV[i][2] = meshDracoOpt.trianglesuv[i * 3 + 2];
        }
    }
    if (!meshDracoOpt.normals.empty()) {
        const size_t normalCount = meshDracoOpt.normals.size() / 3;
        meshDst.Normal.resize(normalCount);
        for (size_t i = 0; i < normalCount; ++i) {
            meshDst.Normal[i][0] = meshDracoOpt.normals[i * 3 + 0];
            meshDst.Normal[i][1] = meshDracoOpt.normals[i * 3 + 1];
            meshDst.Normal[i][2] = meshDracoOpt.normals[i * 3 + 2];
        }
    }

    if (!meshDracoOpt.faceNormals.empty()) {
        const size_t faceNormalCount = meshDracoOpt.faceNormals.size() / 3;
        meshDst.FaceNormal.resize(faceNormalCount);
        for (size_t i = 0; i < faceNormalCount; ++i) {
            meshDst.FaceNormal[i][0] = meshDracoOpt.faceNormals[i * 3 + 0];
            meshDst.FaceNormal[i][1] = meshDracoOpt.faceNormals[i * 3 + 1];
            meshDst.FaceNormal[i][2] = meshDracoOpt.faceNormals[i * 3 + 2];
        }
    }

    if (!meshDracoOpt.colors.empty()) {
        const size_t colorCount = meshDracoOpt.colors.size() / 3;
        meshDst.RGB.resize(colorCount);
        for (size_t i = 0; i < colorCount; ++i) {
            meshDst.RGB[i][0] = meshDracoOpt.colors[i * 3 + 0];
            meshDst.RGB[i][1] = meshDracoOpt.colors[i * 3 + 1];
            meshDst.RGB[i][2] = meshDracoOpt.colors[i * 3 + 2];
        }
    }

    meshDst.Mtllib = meshDracoOpt.header;
}

//============================================================================

int ReturnError(const draco::Status& status) {
    printf("Failed to decode the input file %s\n", status.error_msg());
    return -1;
}

int mcemDecoder::decodeDracoFile(decoderDracoParams &options) {
    std::vector<char> data;
    if (!draco::ReadFileToBuffer(options.input, &data)) {
        printf("Failed opening the input file.\n");
        return -1;
    }

    if (data.empty()) {
        printf("Empty input file.\n");
        return -1;
    }

    // Create a draco decoding buffer. Note that no data is copied in this step.
    draco::DecoderBuffer buffer;
    buffer.Init(data.data(), data.size());

    draco::CycleTimer timer;
    // Decode the input data into a geometry.
    std::unique_ptr<draco::PointCloud> pc;
    draco::Mesh* mesh = nullptr;
    auto type_statusor = draco::Decoder::GetEncodedGeometryType(&buffer);
    if (!type_statusor.ok()) {
        return ReturnError(type_statusor.status());
    }
    const draco::EncodedGeometryType geom_type = type_statusor.value();
    if (geom_type == draco::TRIANGULAR_MESH) {
        timer.Start();
        draco::Decoder decoder;
        auto statusor = decoder.DecodeMeshFromBuffer(&buffer);
        if (!statusor.ok()) {
            return ReturnError(statusor.status());
        }
        std::unique_ptr<draco::Mesh> in_mesh = std::move(statusor).value();
        timer.Stop();
        if (in_mesh) {
            mesh = in_mesh.get();
            pc = std::move(in_mesh);
        }
    }
    else if (geom_type == draco::POINT_CLOUD) {
        // Failed to decode it as mesh, so let's try to decode it as a point cloud.
        timer.Start();
        draco::Decoder decoder;
        auto statusor = decoder.DecodePointCloudFromBuffer(&buffer);
        if (!statusor.ok()) {
            return ReturnError(statusor.status());
        }
        pc = std::move(statusor).value();
        timer.Stop();
    }

    if (pc == nullptr) {
        printf("Failed to decode the input file.\n");
        return -1;
    }

    if (options.output.empty()) {
        // Save the output model into a ply file.
        options.output = options.input + ".ply";
    }

    // Save the decoded geometry into a file.
    const std::string extension = draco::parser::ToLower(
        options.output.size() >= 4
        ? options.output.substr(options.output.size() - 4)
        : options.output);

    if (extension == ".obj") {
        draco::ObjEncoder obj_encoder;
        if (mesh) {
            if (!obj_encoder.EncodeToFile(*mesh, options.output)) {
                printf("Failed to store the decoded mesh as OBJ.\n");
                return -1;
            }
        }
        else {
            if (!obj_encoder.EncodeToFile(*pc, options.output)) {
                printf("Failed to store the decoded point cloud as OBJ.\n");
                return -1;
            }
        }
    }
    else if (extension == ".ply") {
        draco::PlyEncoder ply_encoder;
        if (mesh) {
            if (!ply_encoder.EncodeToFile(*mesh, options.output)) {
                printf("Failed to store the decoded mesh as PLY.\n");
                return -1;
            }
        }
        else {
            if (!ply_encoder.EncodeToFile(*pc, options.output)) {
                printf("Failed to store the decoded point cloud as PLY.\n");
                return -1;
            }
        }
    }
    else if (extension == ".stl") {
        draco::StlEncoder stl_encoder;
        if (mesh) {
            draco::Status s = stl_encoder.EncodeToFile(*mesh, options.output);
            if (s.code() != draco::Status::OK) {
                printf("Failed to store the decoded mesh as STL.\n");
                return -1;
            }
        }
        else {
            printf("Can't store a point cloud as STL.\n");
            return -1;
        }
    }
    else {
        printf("Invalid output file extension. Use .obj .ply or .stl.\n");
        return -1;
    }
    printf("Decoded geometry saved to %s (%" PRId64 " ms to decode)\n",
        options.output.c_str(), timer.GetInMs());
    return 0;

}

//bool EBBasicDecoder::unserialize(std::vector<char>& bitstream) {
//    if(bitstream.empty()) {
//        return false;
//    }
//}

bool mcemDecoder::decodeDracoOptimized(TriMesh<MeshType>& reconMesh,
    std::vector<char>& bitstream) {
    Bitstream bs;
    bs.buffer.clear();
    bs.buffer.resize(bitstream.size());
    std::memcpy(bs.buffer.data(), reinterpret_cast<const uint8_t*>(bitstream.data()), bitstream.size());
    EBBasicDecoder decoder;
    if (!decoder.unserialized(bs)) {
        std::cout << " Failed DecodeMesh From Buffer" << std::endl;
    }
    Model* outputModel = new Model();
    decoder.decode(*outputModel);
    Model meshDracoOpt2 = *outputModel;
    TriMesh<MeshType> tempMesh;
    convertOptimizedBackde(meshDracoOpt2, tempMesh);
    reconMesh = std::move(tempMesh);
    return true;
}

bool mcemDecoder::decodeDraco(TriMesh<MeshType>&           reconMesh,
							 std::vector<char>&           bitstream) {
	draco::Decoder decoder;
	draco::DecoderBuffer decBuffer;
	decBuffer.Init((const char*)bitstream.data(), bitstream.size());
	auto type = draco::Decoder::GetEncodedGeometryType(&decBuffer);
	if (!type.ok()) {
		printf("Draco Failed GetEncodedGeometryType: %s.\n", type.status().error_msg());
		exit(-1);
	}
	auto statusType = draco::Decoder::GetEncodedGeometryType(&decBuffer);
	if (type.value() == draco::TRIANGULAR_MESH) {
		draco::Decoder decoder;
		auto           status = decoder.DecodeMeshFromBuffer(&decBuffer);
		if (!status.ok()) {
			printf("Draco Failed DecodeMeshFromBuffer: %s.\n", status.status().error_msg());
			exit(-1);
		}
		std::unique_ptr<draco::Mesh> decMesh = std::move(status).value();
		if (decMesh) {
			convert(*(decMesh.get()), reconMesh);
		}
		else {
			printf("Draco Failed no in mesh \n");
			exit(-1);
		}
	}
	else {
		printf("Draco Failed no mesh type not supported.\n");
		exit(-1);
	}
	return true;
}

bool EBBasicDecoder::unserialized(Bitstream& bs) {

    minPos = Vec3(0, 0, 0);
    maxPos = Vec3(0, 0, 0);
    minUv = Vec2(0, 0);
    maxUv = Vec2(0, 0);

    size_t byteCounter = 0;

    uint8_t method;
    bs.read(method, byteCounter);

    size_t verticesSize;
    size_t uvcoordsSize;
    size_t clersSize;
    size_t handlesSize;
    size_t handleSizesSize;
    size_t dummySize;

    int8_t flags;
    bs.read(flags, byteCounter);
    cfg.intAttr = flags & (1 << 0);
    hasSeparateUvIndex = flags & (1 << 1);
    cfg.deduplicate = flags & (1 << 2);
    hasFID = flags & (1 << 3);
    /*const bool bopt0 = flags & (1 << 3);
    const bool bopt1 = flags & (1 << 4);
    const bool bopt2 = flags & (1 << 5);
    const bool bopt3 = flags & (1 << 6);
    const bool bopt4 = flags & (1 << 7);*/
    int8_t qval;
    bs.read(qval, byteCounter); qp = --qval;
    bs.read(qval, byteCounter); qt = --qval;
    bs.read(qval, byteCounter); qn = --qval;
    bs.read(qval, byteCounter); qc = --qval;
    bs.readVarUint(verticesSize, byteCounter);
    bs.readVarUint(uvcoordsSize, byteCounter);

    if (qp >= 7 && !cfg.intAttr) {
        bs.readRaw(minPos.x, byteCounter);
        bs.readRaw(minPos.y, byteCounter);
        bs.readRaw(minPos.z, byteCounter);
        bs.readRaw(maxPos.x, byteCounter);
        bs.readRaw(maxPos.y, byteCounter);
        bs.readRaw(maxPos.z, byteCounter);
    }
    if (qt >= 7 && uvcoordsSize != 0 && !cfg.intAttr) {
        bs.readRaw(minUv.x, byteCounter);
        bs.readRaw(minUv.y, byteCounter);
        bs.readRaw(maxUv.x, byteCounter);
        bs.readRaw(maxUv.y, byteCounter);
    }
    bs.readVarUint(numOfTriangles, byteCounter);
    bs.readVarUint(clersSize, byteCounter);
    bs.readVarUint(ccCount, byteCounter);
    bs.readVarUint(handleSizesSize, byteCounter);
    bs.readVarUint(dummySize, byteCounter);

    //payload
    if (hasFID) {
        size_t FaceIdSize;
        bs.readVarUint(FaceIdSize, byteCounter);
        iNotPredictedFaceId.resize(FaceIdSize);
        bs.readVarUint(FaceIdSize, byteCounter);
        iFidsIdIsDifferent.resize(FaceIdSize);
        bs.readVarUint(FaceIdSize, byteCounter);
        iFaceIdIsRight.resize(FaceIdSize);
        bs.readVarUint(FaceIdSize, byteCounter);
        iFaceIdIsLeft.resize(FaceIdSize);
        bs.readVarUint(FaceIdSize, byteCounter);
        iFaceIdIsFacing.resize(FaceIdSize);

        TDecBacTop ad, adR, adL, adF, adD;            ///< pointer to bac
        TComBufferChunk m_adbufferChunk, m_adRbufferChunk, m_adLbufferChunk, m_adFbufferChunk, m_adDbufferChunk;
        
        const auto* const  bufferPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
        uint32_t fidByteCount;
        bs.readVarUint(fidByteCount, byteCounter);
        std::vector<char> tempBuffer(bufferPtr, bufferPtr + fidByteCount);
        if (!m_adbufferChunk.readFromBitstream(tempBuffer)) {
            std::cout << "Fail in readFromBitstream" << std::endl;
        }
        ad.setBitstreamBuffer(m_adbufferChunk);
        ad.initBac();
        init_aec_context_tab();
        for (auto i = 0; i < iNotPredictedFaceId.size(); ++i) {
            iNotPredictedFaceId[i] = ad.parseExpGolombEntropy(2, 0);
        }
        assert(ad.decodeTerminationFlag());
        m_adbufferChunk.reset();
        ad.reset();

        const auto* const  bufferRPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
        uint32_t faceIdRightByteCount;
        bs.readVarUint(fidByteCount, byteCounter);
        std::vector<char> tempBufferR(bufferRPtr, bufferRPtr + faceIdRightByteCount);
        if (!m_adRbufferChunk.readFromBitstream(tempBufferR)) {
            std::cout << "Fail in readFromBitstream" << std::endl;
        }
        adR.setBitstreamBuffer(m_adRbufferChunk);
        adR.initBac();
        init_aec_context_tab();
        for (auto i = 0; i < iFaceIdIsRight.size(); ++i) {
            iFaceIdIsRight[i] = adR.parseEntropysign(0);
        }
        assert(adR.decodeTerminationFlag());
        m_adRbufferChunk.reset();
        adR.reset();

        const auto* const  bufferLPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
        uint32_t faceIdLeftByteCount;
        std::vector<char> tempBufferL(bufferLPtr, bufferLPtr + faceIdLeftByteCount);
        if (!m_adLbufferChunk.readFromBitstream(tempBufferL)) {
            std::cout << "Fail in readFromBitstream" << std::endl;
        }
        adL.setBitstreamBuffer(m_adLbufferChunk);
        adL.initBac();
        init_aec_context_tab();
        for (auto i = 0; i < iFaceIdIsLeft.size(); ++i) {
            iFaceIdIsLeft[i] = adL.parseEntropyeq0(0);
        }
        assert(adL.decodeTerminationFlag());
        m_adLbufferChunk.reset();
        adL.reset();

        const auto* const  bufferFPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
        uint32_t faceIdFacingByteCount;
        std::vector<char> tempBufferF(bufferFPtr, bufferFPtr + faceIdFacingByteCount);
        if (!m_adFbufferChunk.readFromBitstream(tempBufferF)) {
            std::cout << "Fail in readFromBitstream" << std::endl;
        }
        adF.setBitstreamBuffer(m_adFbufferChunk);
        adF.initBac();
        init_aec_context_tab();
        for (auto i = 0; i < iFaceIdIsFacing.size(); ++i) {
            iFaceIdIsFacing[i] = adF.parseEntropyis(0);
        }
        assert(adF.decodeTerminationFlag());
        m_adFbufferChunk.reset();
        adF.reset();

        const auto* const  bufferDPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
        uint32_t fidDByteCount;
        std::vector<char> tempBufferD(bufferDPtr, bufferDPtr + fidDByteCount);
        if (!m_adDbufferChunk.readFromBitstream(tempBufferD)) {
            std::cout << "Fail in readFromBitstream" << std::endl;
        }
        adD.setBitstreamBuffer(m_adDbufferChunk);
        adD.initBac();
        init_aec_context_tab();
        for (auto i = 0; i < iFidsIdIsDifferent.size(); ++i) {
            iFidsIdIsDifferent[i] = adD.parseEntropybit1(0);
        }
        assert(adD.decodeTerminationFlag());
        m_adDbufferChunk.reset();
        adD.reset();
    }

    BitstreamRef bsbit(bs.vector()); // TODO replace with unified parser
    BistreamPosition bpos; // caution not initialized

    // absolute start positions
    size_t sverticesSize;
    {
        bs.readVarUint(sverticesSize, byteCounter);
        sVertices.resize(sverticesSize);

        bpos.bytes_ = byteCounter;
        bpos.bits_ = 0;
        bsbit.setPosition(bpos);

        for (auto& pos : sVertices) {
            for (int32_t k = 0; k < 3; ++k) {
                pos[k] = bsbit.read(qp);
            }
        }
        while (!bsbit.byteAligned()) bsbit.read(1);
        byteCounter = bsbit.getPosition().bytes_;
    }
    // absolute start uv coords
    size_t suvcoordsSize;
    if (qt >= 0)
    {
        if (hasSeparateUvIndex)
            bs.readVarUint(suvcoordsSize, byteCounter);
        else
            suvcoordsSize = sverticesSize;
        sUVCoords.resize(suvcoordsSize);

        bpos.bytes_ = byteCounter;
        bpos.bits_ = 0;
        bsbit.setPosition(bpos);

        for (auto& uv : sUVCoords) {
            for (int32_t k = 0; k < 2; ++k) {
                uv[k] = bsbit.read(qt);
            }
        }
        while (!bsbit.byteAligned()) bsbit.read(1);
        byteCounter = bsbit.getPosition().bytes_;
    }

    // decode position residuals
    {
        uint32_t posByteCount = 0;
        bs.readVarUint(posByteCount, byteCounter);
        uint8_t gshift = 0;
        bs.read(gshift, byteCounter);

        const auto bias = 3;
        const auto bctx = 2;
        TDecBacTop ad;            ///< pointer to bac
        TComBufferChunk m_adbufferChunk;
        const auto* const  bufferPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
        byteCounter += posByteCount;

        std::vector<char> tempBuffer(bufferPtr, bufferPtr + posByteCount);
        if (!m_adbufferChunk.readFromBitstream(tempBuffer)) {
            std::cout << "Fail in readFromBitstream" << std::endl;
        }
        ad.setBitstreamBuffer(m_adbufferChunk);
        ad.initBac();
        init_aec_context_tab();
        const auto biasExp = 2;
        iVertices.resize(verticesSize);
        bool islow = true;
        for (int32_t k = 0; k < 3; ++k) { // better in this case to loop through all x then y then z ... or use sep ctx for those
            for (auto i = 0; i < verticesSize; ++i) {
                long long value = 0;
                bool ispos = true;
                if (!ad.parseEntropyeq0(k))
                {
                    ++value; // implied by not is z
                    ispos = !ad.parseEntropysign(k);
                    for (int k = 0; k < bias; ++k)
                    {
                        const auto ctx = min(k, bctx - 1);
                        if (!ad.parseEntropybitxy(islow, ctx))
                            break;
                        ++value;
                    }
                    islow = value < (bias + 1); // +1 cause by +1 as not Z
                }
                else
                    islow = true;
                if (value == (bias + 1))
                    value += ad.parseExpGolombEntropy(gshift, k);
                value = ispos ? value : -value;
                iVertices[i][k] = value;
            }
        }
        assert(ad.decodeTerminationFlag());
        m_adbufferChunk.reset();
        ad.reset();
    }

    // decode uv residuals
    if (qt >= 0)
    {
        {
            uint32_t uvByteCount = 0;
            bs.readVarUint(uvByteCount, byteCounter);
            uint8_t gshift = 0;
            bs.read(gshift, byteCounter);
            TDecBacTop ad;            ///< pointer to bac
            TComBufferChunk m_adbufferChunk;

            const auto bias = 3;
            const auto bctx = 2;
            const auto* const  bufferPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
            byteCounter += uvByteCount;
            std::vector<char> tempBuffer(bufferPtr, bufferPtr + uvByteCount);
            if (!m_adbufferChunk.readFromBitstream(tempBuffer)) {
                std::cout << "Fail in readFromBitstream" << std::endl;
            }
            ad.setBitstreamBuffer(m_adbufferChunk);
            ad.initBac();
            init_aec_context_tab();
            iUVCoords.resize(uvcoordsSize);
            bool islow = true;
            for (auto i = 0; i < uvcoordsSize; ++i) {
                for (int32_t k = 0; k < 2; ++k) {
                    int value = 0;
                    bool ispos = true;
                    if (!ad.parseEntropyeq0(k))
                    {
                        ++value; // implied by not is z
                        ispos = !ad.parseEntropysign(k);
                        for (int k = 0; k < bias; ++k)
                        {
                            const auto ctx = min(k, bctx - 1);
                            if (!ad.parseEntropybitxy(islow, ctx))
                                break;
                            ++value;
                        }
                        islow = value < (bias + 1); // +1 cause by +1 as not Z
                    }
                    else
                        islow = true;
                    if (value == (bias + 1))
                        value += ad.parseExpGolombEntropy(gshift, k);
                    value = ispos ? value : -value;
                    iUVCoords[i][k] = value;
                }
            }
            assert(ad.decodeTerminationFlag());
            m_adbufferChunk.reset();
            ad.reset();
        }

        // extra data for mpara 
        if (cfg.uvPred == EBConfig::UvPred::STRETCH)
        {
            {// no coder selection yet for uv orientation
                uint32_t nbOrientations = 0;
                bs.readVarUint(nbOrientations, byteCounter);
                iOrientations.resize(nbOrientations);
                if (nbOrientations)
                {
                    uint32_t uvOrientationByteCount = 0;
                    bs.readVarUint(uvOrientationByteCount, byteCounter);

                    TDecBacTop ad;            ///< pointer to bac
                    TComBufferChunk m_adbufferChunk;

                    const auto* const  bufferPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
                    byteCounter += uvOrientationByteCount;
                    std::vector<char> tempBuffer(bufferPtr, bufferPtr + uvOrientationByteCount);
                    if (!m_adbufferChunk.readFromBitstream(tempBuffer)) {
                        std::cout << "Fail in readFromBitstream" << std::endl;
                    }
                    ad.setBitstreamBuffer(m_adbufferChunk);
                    ad.initBac();
                    init_aec_context_tab();
                    for (uint32_t j = 0; j < nbOrientations; j++) {
                        iOrientations[j] = ad.parseEntropysign(0);
                    }
                    assert(ad.decodeTerminationFlag());
                    m_adbufferChunk.reset();
                    ad.reset();
                }
            }
        }
        // extra data when separate uv indices 
        if (hasSeparateUvIndex)
        {
            uint32_t nbUVvertices = 0;
            bs.readVarUint(nbUVvertices, byteCounter);
            UVvertices.resize(nbUVvertices);
            uint32_t NVByteCount = 0;
            bs.readVarUint(NVByteCount, byteCounter);
            uint8_t gshift = 0;
            bs.read(gshift, byteCounter);

            const auto bias = 3;
            TDecBacTop ad;            ///< pointer to bac
            TComBufferChunk m_adbufferChunk;
            const auto* const  bufferPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
            byteCounter += NVByteCount;
            std::vector<char> tempBuffer(bufferPtr, bufferPtr + NVByteCount);
            if (!m_adbufferChunk.readFromBitstream(tempBuffer)) {
                std::cout << "Fail in readFromBitstream" << std::endl;
            }
            ad.setBitstreamBuffer(m_adbufferChunk);
            ad.initBac();
            init_aec_context_tab();
            bool islow = true;
            for (auto i = 0; i < nbUVvertices; ++i) {
                int value = 0;
                {
                    if (!ad.parseEntropyeq0(0))
                    {
                        ++value; // implied by not is z
                        for (int k = 0; k < bias; ++k)
                        {
                            if (!ad.parseEntropybitxy(islow, k))
                                break;
                            ++value;
                        }
                        islow = value < (bias + 1);
                    }
                    else
                        islow = true;
                    if (value == (bias + 1))
                        value += ad.parseExpGolombEntropy(gshift, 0);
                }
                UVvertices[i] = value;
            }
            assert(ad.decodeTerminationFlag());
            m_adbufferChunk.reset();
            ad.reset();
        }
    }

    const char codeToChar[8] = { 'C','S',0,'L',0,'R',0,'E' };

    // Topology
    {
        uint32_t topoByteCount = 0;
        bs.readVarUint(topoByteCount, byteCounter);

        TDecBacTop ad;            ///< pointer to bac
        TComBufferChunk m_adbufferChunk;
        int prev = 0;
        int prevprev = 0;
        int Crun = 0;

        const auto* const  bufferPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
        byteCounter += topoByteCount;
        std::vector<char> tempBuffer(bufferPtr, bufferPtr + topoByteCount);
        if (!m_adbufferChunk.readFromBitstream(tempBuffer)) {
            std::cout << "Fail in readFromBitstream" << std::endl;
        }
        ad.setBitstreamBuffer(m_adbufferChunk);
        ad.initBac();
        init_aec_context_tab();
        iClers.resize(clersSize);
        int pS = 0; //'C'
        bool useExtended = (clersSize > 3000); // fixed threshold is this basic variant
        for (auto i = 0; i < clersSize; ++i) {
            int32_t value = ad.parseEntropyis(pS);
            if (value)
            {
                const auto bit1 = ad.parseEntropybit1(pS);
                const auto bit2 = bit1 ? ad.parseEntropybit12(pS) : ad.parseEntropybit02(pS);
                value |= bit1 << 1;
                value |= bit2 << 2;

            }
            prevprev = prev;
            prev = (value + 1) >> 1; // C:0->0, S:1->1, L:3->2, R:5->3, E:7->4
            //Crun = value > 0 ? 0 : Crun + 1;
            Crun = (value == 0) ? Crun + 1 : 0;
            switch (prev) {
            case 0:// prev is C
                pS = !useExtended ? 0 : Crun < 2 ? 0 : Crun < 7 ? 1 : 2;
                break;
            case 1:// prev is S
                pS = 3;
                break;
            case 2:// prev is L
                pS = 4;
                break;
            case 3:// prev is R
                pS = 5 + (prevprev == 0/*C*/ ? 0 : prevprev == 3/*R*/ ? 1 : 2);
                break;
            case 4:// prev is E
                pS = 8;
                break;
            }
            iClers[i] = codeToChar[value];
        }
        assert(ad.decodeTerminationFlag());
        m_adbufferChunk.reset();
        ad.reset();
        std::cout << "  Topology bytes = " << topoByteCount << ", bpf = " << 8.0 * (float)topoByteCount / clersSize << std::endl;
    }

    {// MarkingS
        uint32_t nbMarkingS = 0;
        bs.readVarUint(nbMarkingS, byteCounter);
        MarkingS.resize(nbMarkingS);
        uint32_t MSByteCount = 0;
        bs.readVarUint(MSByteCount, byteCounter);
        uint8_t gshift = 0;
        bs.read(gshift, byteCounter);

        const auto bias = 3;

        TDecBacTop ad;            ///< pointer to bac
        TComBufferChunk m_adbufferChunk;
        const auto* const  bufferPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
        byteCounter += MSByteCount;
        std::vector<char> tempBuffer(bufferPtr, bufferPtr + MSByteCount);
        if (!m_adbufferChunk.readFromBitstream(tempBuffer)) {
            std::cout << "Fail in readFromBitstream" << std::endl;
        }
        ad.setBitstreamBuffer(m_adbufferChunk);
        ad.initBac();
        init_aec_context_tab();
        bool islow = true;
        for (auto i = 0; i < MarkingS.size(); ++i) {
            int value = 0;
            {
                if (!ad.parseEntropysign(0))
                {
                    ++value;
                    for (int k = 0; k < bias; ++k)
                    {
                        if (!ad.parseEntropybitxy(islow, k))
                            break;
                        ++value;
                    }
                    islow = value < (bias + 1);
                }
                else
                    islow = true;
                if (value == (bias + 1))
                    value += ad.parseExpGolombEntropy(gshift, 0);
            }
         
            MarkingS[i] = value;
        }
        assert(ad.decodeTerminationFlag());
        m_adbufferChunk.reset();
        ad.reset();
    }

    {
        int OrderSSize;
        bs.readVarUint(OrderSSize, byteCounter);
        OrderS.resize(OrderSSize);
        int shift = 0;
        int delta;
        for (auto i = 0; i < OrderS.size(); ++i) {
            bs.readVarUint(delta, byteCounter);
            delta = ConvertSymbolToSignedInt(delta);
            shift += delta;
            OrderS[i] = shift;
        }

        int OrderBoundarySize;
        bs.readVarUint(OrderBoundarySize, byteCounter);
        OrderBoundary.resize(OrderBoundarySize);
        shift = 0;
        for (auto i = 0; i < OrderBoundary.size(); ++i) {
            bs.readVarUint(delta, byteCounter);
            delta = ConvertSymbolToSignedInt(delta);
            shift += delta;
            OrderBoundary[i] = shift;
        }
    }


    {
        iHandleSizes.resize(ccCount, 0);
        handlesSize = 0;
        int index = 0;
        int size = 0;
        for (auto i = 0; i < handleSizesSize / 2; ++i) {
            int dindex;
            int dsize;
            bs.readVarUint(dindex, byteCounter);
            bs.readVarUint(dsize, byteCounter);
            index += dindex;
            size += dsize;
            handlesSize = size;
            iHandleSizes[index] = handlesSize;
        }

        if (handlesSize)
        {
            iHandles.resize(handlesSize);

            TDecBacTop ad;
            TComBufferChunk m_adbufferChunk;
            const auto nexp = 8;
            const auto capexp = 3;

            uint32_t handleByteCount;
            bs.readVarUint(handleByteCount, byteCounter);
            const auto* const  bufferPtr = reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
            byteCounter += handleByteCount;
            std::vector<char> tempBuffer(bufferPtr, bufferPtr + handleByteCount);
            if (!m_adbufferChunk.readFromBitstream(tempBuffer)) {
                std::cout << "Fail in readFromBitstream" << std::endl;
            }
            ad.setBitstreamBuffer(m_adbufferChunk);
            ad.initBac();
            init_aec_context_tab();
            int prev1 = 0;
            int prev2 = 0;
            for (auto i = 0; i < handlesSize / 2; i++) {
                bool isNonZero = ad.parseEntropysign(0) != 0;
                bool h2offset = false;

                if (isNonZero) {
                    h2offset = ad.parseEntropysign(0) != 0;
                }
                int h2shift = 0;
                if (isNonZero) {
                    h2shift = h2offset ? 2 : 1;
                }

                int nb = 1;
                while (ad.parseEntropyis(0) != 0) {
                    nb++;
                }

                int val = 0;
                for (int j = 0; j < 4 * nb; ++j) {
                    val = (val << 1) | ad.parseEntropyis(0);
                }

                bool isneg = val & 1;
                val = (val + (isneg ? 1 : 0)) >> 1;
                val = isneg ? -val : val;

                auto cur1 = prev1 + val;
                iHandles[2 * i + 0] = (3 * cur1 + 2);
                prev1 = cur1;

                nb = 1;
                while (ad.parseEntropysign(0) != 0) {
                    nb++;
                }

                val = 0;
                for (int j = 0; j < 4 * nb; ++j) {
                    val = (val << 1) | ad.parseEntropysign(0);
                }

                isneg = val & 1;
                val = (val + (isneg ? 1 : 0)) >> 1;
                val = isneg ? -val : val;

                auto cur2 = prev2 + val;
                iHandles[2 * i + 1] = (3 * cur2 + 1) + h2shift;
                prev2 = cur2;
            }
           
            assert(ad.decodeTerminationFlag());
            m_adbufferChunk.reset();
            ad.reset();
        }
    }

    {
        iDummyVertices.resize(dummySize);
        int shift = 0;
        int delta;
        for (auto i = 0; i < iDummyVertices.size(); ++i) {
            bs.readVarUint(delta, byteCounter);
            shift += delta;
            iDummyVertices[i] = shift;
        }
    }

    numSplitVert = 0;
    numAddedDupVert = 0;
    if (cfg.deduplicate)
    {
        size_t numDuplicatedVertices;
        bs.readVarUint(numDuplicatedVertices, byteCounter);
        iDuplicateSplitVertexIdx.resize(numDuplicatedVertices);
        if (iDuplicateSplitVertexIdx.size())
        {
            for (auto i = 0; i < numDuplicatedVertices; ++i)
            {
                uint32_t value;
                bs.readVarUint(value, byteCounter);
                iDuplicateSplitVertexIdx[i] = value;
                numSplitVert = max(numSplitVert, (int)value + 1);
            }
            numAddedDupVert = numDuplicatedVertices - numSplitVert;
            uint32_t isdupByteCount = 0;
            bs.readVarUint(isdupByteCount, byteCounter);

            TDecBacTop ad;
            TComBufferChunk m_adbufferChunk;

            const auto* const  bufferPtr =
                reinterpret_cast<const char*>(bs.buffer.data() + byteCounter);
            byteCounter += isdupByteCount;
            std::vector<char> tempBuffer(bufferPtr, bufferPtr + isdupByteCount);
            if (!m_adbufferChunk.readFromBitstream(tempBuffer)) {
                std::cout << "Fail in readFromBitstream" << std::endl;
            }
            ad.setBitstreamBuffer(m_adbufferChunk);
            ad.initBac();
            init_aec_context_tab();
            const auto numOfVertices = iVertices.size() + sVertices.size() + iDummyVertices.size() + numAddedDupVert;
            isVertexDup.resize(numOfVertices);
            for (uint32_t i = 0; i < numOfVertices; i++)
            {
                isVertexDup[i] = ad.parseEntropysign(0);
            }
            assert(ad.decodeTerminationFlag());
            m_adbufferChunk.reset();
            ad.reset();
        }

    }

    return true;
}

void EBBasicDecoder::postReindex()
{
    std::vector<int> newIdx(_ovTable.positions.size(), -1);   // -1 for debug, could be left uninitialized
    std::vector<DVec3> newPos(_ovTable.positions.size());
    // we need to swap uvcoords also if same index
    // and potentially all other attributes sharing the position index
    std::vector<Vec2> newUV(hasSeparateUvIndex ? 0 : _ovTable.positions.size());

    // the O table was not shifted after per CC computation, we do it now
    // shift only if sart corner is not the first one
    for (auto i = 1; i < ccStartCorners.size(); ++i)
    {
        // shift the protion related to the current corner i, between i and i+1 or O.size if last one
        const auto cEnd = ((i + 1) < ccStartCorners.size()) ? ccStartCorners[i + 1] : _ovTable.O.size();
        for (size_t j = ccStartCorners[i]; j < cEnd; ++j)
            _ovTable.O[j] += ccStartCorners[i];
    }

    // generate an efficient traversal order to be GPU cache friendly
    // and to perform better motion estimation in V-DMC
    PredictionVertexTraverser traverser;
    traverser.init(&_ovTable, _ovTable.getPositionCount(), _ovTable.getTriangleCount());
    for (auto corner : ccStartCorners) {
        auto oldSize = traverser.visitedCorners.size();
        traverser.traverse(corner);
    }

    // we reindex using this new order
    for (auto i = 0; i < traverser.visitedCorners.size(); ++i) {
        const auto vIdx = _ovTable.v(traverser.visitedCorners[i]);
        newIdx[vIdx] = i;
        newPos[i] = _ovTable.positions[vIdx];
        if (!hasSeparateUvIndex && _ovTable.uvcoords.size() != 0)
            newUV[i] = _ovTable.uvcoords[vIdx];
    }

    //_ovTable.positions.swap(newPos);
    for (const auto& vec : newPos) {
        _ovTable.positions.push_back(Vec3(static_cast<float>(vec.x),
            static_cast<float>(vec.y),
            static_cast<float>(vec.z)));
    }
    if (!hasSeparateUvIndex)
        _ovTable.uvcoords.swap(newUV);

    for (auto v = 0; v < iDummyVertices.size(); ++v) {
        iDummyVertices[v] = newIdx[iDummyVertices[v]];
    }

    for (auto v = 0; v < _ovTable.V.size(); ++v) {
        _ovTable.V[v] = newIdx[_ovTable.V[v]];
    }

    // those need to be sorted ... or no longer neeeded if reindexing already processes those
    std::sort(iDummyVertices.begin(), iDummyVertices.end());
}
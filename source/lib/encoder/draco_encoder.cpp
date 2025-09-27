#pragma once
#include "draco/compression/config/compression_shared.h"
#include "draco/compression/mesh/mesh_edgebreaker_encoder_impl.h"
#include "draco/compression/mesh/mesh_edgebreaker_decoder_impl.h"
#include "draco/mesh/mesh.h"
#include "draco/compression/encode.h"
#include "draco/compression/expert_encode.h"
#include "draco/core/cycle_timer.h"
#include "draco/io/file_utils.h"
#include "draco/io/mesh_io.h"
#include "draco/io/point_cloud_io.h"

#include "draco/io/obj_encoder.h"
#include "draco/io/parser_utils.h"

#include "encoder.hpp"

#include "encBacTop.h"
#include "comBacCore.h"
#include "mesh.hpp"
#include <iomanip>  
using namespace draco;
//============================================================================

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

//============================================================================

template<typename T>
void
convert(TriMesh<T> const& meshSrc, draco::Mesh& meshDraco, int input_pos_bitdepth) {
	auto const& xyzCount = meshSrc.XYZ.size();
	auto const& uvCount = meshSrc.UV.size();
	auto const& normalCount = meshSrc.Normal.size();
	auto const& faceCount = meshSrc.FaceXYZ.size();
	meshDraco.SetNumFaces(faceCount);
	meshDraco.set_num_points(3 * faceCount);
	
	int                      xyzAttIdx, uvAttIdx, normalAttIdx;
	const bool               use_identity_mapping = false;
	
	if (input_pos_bitdepth < 32) {
		draco::GeometryAttribute ga;
		ga.Init(draco::GeometryAttribute::POSITION, nullptr, 3, draco::DT_INT32, false, sizeof(int32_t) * 3, 0);
		xyzAttIdx = meshDraco.AddAttribute(ga, use_identity_mapping, xyzCount);

		if (uvCount > 0) {
			draco::GeometryAttribute ga;
			ga.Init(draco::GeometryAttribute::TEX_COORD, nullptr, 2, draco::DT_INT32, false, sizeof(int32_t) * 2, 0);
			uvAttIdx = meshDraco.AddAttribute(ga, use_identity_mapping, uvCount);
		}

		if (normalCount > 0) {
			draco::GeometryAttribute ga;
			ga.Init(draco::GeometryAttribute::NORMAL, nullptr, 3, draco::DT_INT32, false, sizeof(int32_t) * 3, 0);
			normalAttIdx = meshDraco.AddAttribute(ga, use_identity_mapping, normalCount);
		}

		draco::AttributeValueIndex xyzAttValIdx(0), uvAttValIdx(0), normalAttValIdx(0);
		for (uint32_t i = 0; i < xyzCount; ++i) {
			Vector3D<int32_t> xyz(meshSrc.XYZ[i]);
			meshDraco.attribute(xyzAttIdx)->SetAttributeValue(xyzAttValIdx++, xyz.data());
		}
		if (uvCount > 0) {
			for (uint32_t i = 0; i < uvCount; ++i) {
				Vector2D<int32_t> uv(meshSrc.UV[i]);
				meshDraco.attribute(uvAttIdx)->SetAttributeValue(uvAttValIdx++, uv.data());
			}
		}
		if (normalCount > 0) {
			for (uint32_t i = 0; i < normalCount; ++i) {
				Vector3D<int32_t> normal(meshSrc.Normal[i]);
				meshDraco.attribute(normalAttIdx)->SetAttributeValue(normalAttValIdx++, normal.data());
			}
		}
	}
	else {
		draco::GeometryAttribute ga;
		ga.Init(draco::GeometryAttribute::POSITION, nullptr, 3, draco::DT_INT64, false, sizeof(int64_t) * 3, 0);
		xyzAttIdx = meshDraco.AddAttribute(ga, use_identity_mapping, xyzCount);

		if (uvCount > 0) {
			draco::GeometryAttribute ga;
			ga.Init(draco::GeometryAttribute::TEX_COORD, nullptr, 2, draco::DT_INT64, false, sizeof(int64_t) * 2, 0);
			uvAttIdx = meshDraco.AddAttribute(ga, use_identity_mapping, uvCount);
		}

		if (normalCount > 0) {
			draco::GeometryAttribute ga;
			ga.Init(draco::GeometryAttribute::NORMAL, nullptr, 3, draco::DT_INT64, false, sizeof(int64_t) * 3, 0);
			normalAttIdx = meshDraco.AddAttribute(ga, use_identity_mapping, normalCount);
		}

		draco::AttributeValueIndex xyzAttValIdx(0), uvAttValIdx(0), normalAttValIdx(0);
		for (uint32_t i = 0; i < xyzCount; ++i) {
			Vector3D<int64_t> xyz(meshSrc.XYZ[i]);
			meshDraco.attribute(xyzAttIdx)->SetAttributeValue(xyzAttValIdx++, xyz.data());
		}
		if (uvCount > 0) {
			for (uint32_t i = 0; i < uvCount; ++i) {
				Vector2D<int64_t> uv(meshSrc.UV[i]);
				meshDraco.attribute(uvAttIdx)->SetAttributeValue(uvAttValIdx++, uv.data());
			}
		}
		if (normalCount > 0) {
			for (uint32_t i = 0; i < normalCount; ++i) {
				Vector3D<int64_t> normal(meshSrc.Normal[i]);
				meshDraco.attribute(normalAttIdx)->SetAttributeValue(normalAttValIdx++, normal.data());
			}
		}
	}


	for (uint32_t i = 0; i < faceCount; ++i) {
		draco::Mesh::Face face;
		Vector3D<int32_t> faceXYZ(meshSrc.FaceXYZ[i]);
		for (uint32_t j = 0; j < 3; ++j) {
			face[j] = 3 * i + j;
			meshDraco.attribute(xyzAttIdx)->SetPointMapEntry(face[j], draco::AttributeValueIndex(faceXYZ[j]));
		}
		if (uvCount > 0) {
			Vector3D<int32_t> faceUV(meshSrc.FaceUV[i]);
			for (uint32_t j = 0; j < 3; ++j) {
				meshDraco.attribute(uvAttIdx)->SetPointMapEntry(face[j], draco::AttributeValueIndex(faceUV[j]));
			}
		}
		if (normalCount > 0) {
			Vector3D<int32_t> normalUV(meshSrc.FaceNormal[i]);
			for (uint32_t j = 0; j < 3; ++j) {
				meshDraco.attribute(normalAttIdx)->SetPointMapEntry(face[j], draco::AttributeValueIndex(normalUV[j]));
			}
		}
		meshDraco.SetFace(draco::FaceIndex(i), face);
	}
	meshDraco.DeduplicatePointIds();
}

void
convertOptimized(TriMesh<MeshType> const& meshSrc, draco::Model& meshDracoOpt) {

	const auto vertexCount = meshSrc.XYZ.size();
	const auto faceCount = meshSrc.FaceXYZ.size();

	bool hasUV = !meshSrc.UV.empty() && meshSrc.FaceUV.size() == faceCount;
	bool hasNormal = !meshSrc.Normal.empty() && meshSrc.FaceNormal.size() == faceCount;
	bool hasColor = meshSrc.RGB.size() == vertexCount;

	for (size_t i = 0; i < vertexCount; ++i) {
		const auto& pos = meshSrc.XYZ[i];
		meshDracoOpt.vertices.push_back(static_cast<float>(pos[0]));
		meshDracoOpt.vertices.push_back(static_cast<float>(pos[1]));
		meshDracoOpt.vertices.push_back(static_cast<float>(pos[2]));
	}

	for (size_t i = 0; i < faceCount; ++i) {
		meshDracoOpt.triangles.push_back(meshSrc.FaceXYZ[i][0]);
		meshDracoOpt.triangles.push_back(meshSrc.FaceXYZ[i][1]);
		meshDracoOpt.triangles.push_back(meshSrc.FaceXYZ[i][2]);
	}

	if (hasUV) {
		for (size_t i = 0; i < meshSrc.UV.size(); ++i) {
			const auto& uv = meshSrc.UV[i];
			meshDracoOpt.uvcoords.push_back(static_cast<float>(uv[0]));
			meshDracoOpt.uvcoords.push_back(static_cast<float>(uv[1]));
		}
		for (size_t i = 0; i < faceCount; ++i) {
			meshDracoOpt.trianglesuv.push_back(meshSrc.FaceUV[i][0]);
			meshDracoOpt.trianglesuv.push_back(meshSrc.FaceUV[i][1]);
			meshDracoOpt.trianglesuv.push_back(meshSrc.FaceUV[i][2]);
		}
	}

	if (hasNormal) {
		for (size_t i = 0; i < meshSrc.Normal.size(); ++i) {
			const auto& n = meshSrc.Normal[i];
			meshDracoOpt.normals.push_back(static_cast<float>(n[0]));
			meshDracoOpt.normals.push_back(static_cast<float>(n[1]));
			meshDracoOpt.normals.push_back(static_cast<float>(n[2]));
		}
	}

	if (hasNormal) {
		for (size_t i = 0; i < faceCount; ++i) {
			const auto& v0 = meshSrc.XYZ[meshSrc.FaceXYZ[i][0]];
			const auto& v1 = meshSrc.XYZ[meshSrc.FaceXYZ[i][1]];
			const auto& v2 = meshSrc.XYZ[meshSrc.FaceXYZ[i][2]];
			Vector3D<MeshType> fnormal = ((v1 - v0) ^ (v2 - v0)).normalized();
			meshDracoOpt.faceNormals.push_back(static_cast<float>(fnormal[0]));
			meshDracoOpt.faceNormals.push_back(static_cast<float>(fnormal[1]));
			meshDracoOpt.faceNormals.push_back(static_cast<float>(fnormal[2]));
		}
	}

	if (hasColor) {
		for (size_t i = 0; i < meshSrc.RGB.size(); ++i) {
			const auto& c = meshSrc.RGB[i];
			meshDracoOpt.colors.push_back(static_cast<float>(c[0]));
			meshDracoOpt.colors.push_back(static_cast<float>(c[1]));
			meshDracoOpt.colors.push_back(static_cast<float>(c[2]));
		}
	}

	meshDracoOpt.header = meshSrc.Mtllib;
}

void convertOptimizedBack(const draco::Model& meshDracoOpt, TriMesh<MeshType>& meshDst) {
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
	if(!meshDracoOpt.trianglesuv.empty()){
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

// output shall be pristine
bool ModelConverter::convertModelToCTMesh(const Model& input, CTMesh& output, bool keepTrackOfVertexDeduplications) {
	int  i, j, c;

	const auto nverts = input.getPositionCount();
	const auto nuv = input.getUvCount();
	const auto ntrigs = input.getTriangleCount();

	bool hasUv = false;
	bool hasSeparateUvIndex = false;
	if (input.getUvCount() == input.getPositionCount()) {
		if (input.trianglesuv.size() == 0) {
			hasUv = true;
		}
		// costly path, there are two separate tables         
		else
		{
			hasUv = true;
			// but they are similar we can work using the position one
			hasSeparateUvIndex = (input.trianglesuv != input.triangles);
		}
	}
	// we can still have
	else if (input.trianglesuv.size() == input.triangles.size())
	{
		// this is a case with separate index - we use TC
		hasUv = true;
		hasSeparateUvIndex = true;
	}

	// we should replicate uv handling for all attributes where separate tables could be used
	// for now restricted to no separate index for other attributes
	const bool hasNrm = (input.getNormalCount() == input.getPositionCount());
	const bool hasCol = (input.getColorCount() == input.getPositionCount());

	output.V.resize(3 * ntrigs, -1);
	output.TC.resize(3 * ntrigs, -1);
	output.O.resize(3 * ntrigs, -2);
	output.positions.resize(nverts);
	if (hasUv)
	{
		output.uvcoords.resize(nuv);
		if (hasSeparateUvIndex)
			output.OTC.resize(3 * ntrigs, -2);
	}
	if (hasNrm)
		output.normals.resize(nverts);
	if (hasCol)
		output.colors.resize(nverts);

	for (i = 0; i < nverts; i++)
	{
		output.positions[i] = input.fetchPosition(i);
		if (hasNrm)
			output.normals[i] = input.fetchNormal(i);
		if (hasCol)
			output.colors[i] = input.fetchColor(i);
	}
	if (hasUv)
	{
		for (i = 0; i < nuv; i++)
		{
			output.uvcoords[i] = input.fetchUv(i);
		}
	}

	// Assigns corner to vertices 
	for (i = 0; i < ntrigs; i++)
	{
		output.V[3 * i + 0] = input.triangles[i * 3];
		output.V[3 * i + 1] = input.triangles[i * 3 + 1];
		output.V[3 * i + 2] = input.triangles[i * 3 + 2];
		if (hasSeparateUvIndex) { // V used instead of TC if not hasSeparateUvIndex
			output.TC[3 * i + 0] = input.trianglesuv[i * 3];
			output.TC[3 * i + 1] = input.trianglesuv[i * 3 + 1];
			output.TC[3 * i + 2] = input.trianglesuv[i * 3 + 2];
		}
		// we should extend with other attributes there - similarly for normal ...
	}

	// Get vertices' stars
	std::multimap<std::pair<int, int>, int> adjacency;

	// attempt to pair matching half hedges
	for (c = 0; c < 3 * ntrigs; c++)
	{
		i = output.V[output.n(c)];
		j = output.V[output.p(c)];
		const auto k = output.V[c];
		// skip degenerated // but should be disconsidered later also !!? ... or will result in separate coding of degenerate tri
		if ((i == j) || (i == k) || (j == k))
		{
			std::cout << "!!! CAUTION degenerated" << std::endl;
			continue;
		}
		// if ordered edges do match, set opposite - as done in draco - but wrong (non optimal) pairing could result
		// should we break all and reconnect later ?
		auto pos = adjacency.find(std::pair<int, int>(j, i)); // should have opposite winding
		// matching corner ?
		if (pos != adjacency.end())
		{
			// skip mirror case
			if (k == output.V[pos->second])
				continue;
			output.O[c] = pos->second;
			output.O[output.O[c]] = c;
			adjacency.erase(pos); // would be faster with big vector ?
		}
		else
		{
			// multi map requird here for completeness - or vector of half edge data
			adjacency.insert({ std::pair<int, int>(i, j), c });
		}
	}
	adjacency.clear();

	//////////////////////////////////////////////////////
	// FOLLOWING PORTION OF CODE IS ADAPTED AND EXTENDED FROM GOOGLE DRACO
	// https://github.com/google/draco/blob/master/LICENSE
	// related license fro draco is replicated at the end of this file

	// break remaining manifold by analysing vertex indices in 1-rings around corners
	std::vector<int> MC(output.V.size(), false); // Corners marking array
	if (true)
	{
		std::vector<std::pair<int, int>> sink_vertices; // vert , corner
		bool mesh_connectivity_updated = false;
		do {
			mesh_connectivity_updated = false;
			for (c = 0; c < 3 * ntrigs; c++)
			{
				if (MC[c]) continue;
				sink_vertices.clear();
				int first_c = c;
				int current_c = c;
				int next_c;
				while (next_c = output.n(output.O[output.n(current_c)]),
					next_c != first_c && next_c >= 0 && !MC[next_c]) {
					current_c = next_c;
				}
				first_c = current_c;
				do {
					MC[current_c] = true;
					const int sink_c = output.n(current_c);
					const int sink_v = output.V[sink_c];

					const int edge_corner = output.p(current_c);
					bool vertex_connectivity_updated = false;
					for (auto&& attached_sink_vertex : sink_vertices) {
						if (attached_sink_vertex.first == sink_v) {
							const int other_edge_corner = attached_sink_vertex.second;
							const int opp_edge_corner = output.O[edge_corner];
							if (opp_edge_corner == other_edge_corner) continue;

							const int opp_other_edge_corner = output.O[other_edge_corner];
							if (opp_edge_corner >= 0)
								output.O[opp_edge_corner] = -2;
							if (opp_other_edge_corner >= 0)
								output.O[opp_other_edge_corner] = -2;
							if (edge_corner >= 0)
								output.O[edge_corner] = -2;
							if (other_edge_corner >= 0)
								output.O[other_edge_corner] = -2;
							vertex_connectivity_updated = true;
							break;
						}
					}
					if (vertex_connectivity_updated) {
						mesh_connectivity_updated = true;
						break;
					}
					std::pair<int, int> new_sink_vert;
					new_sink_vert.first = output.V[output.p(current_c)];
					new_sink_vert.second = sink_c;
					sink_vertices.push_back(new_sink_vert);
					current_c = output.p(output.O[output.p(current_c)]);
				} while (current_c != first_c && current_c >= 0);

			}
		} while (mesh_connectivity_updated);
	}

	// duplicate points where needed
	std::vector<bool> M(output.positions.size(), false);	 // Vertex marking array
	MC.assign(output.V.size(), false);                   // resets corners marked
	std::vector<std::pair<int, int>> matchedOpposites;
	int pairedAfterManifoldSplit = 0;
	auto numVertex = output.positions.size();
	int addedVertices = 0;
	int numSplitVertices = 0;
	output.duplicatesMap.clear();
	for (c = 0; c < 3 * ntrigs; c++)
	{
		bool manifoldVertex = false;
		if (MC[c]) continue;
		auto vertexIndex = output.V[c];
		if (M[vertexIndex])
		{
			manifoldVertex = true;
			M.push_back(false);
			output.positions.push_back(output.positions[vertexIndex]);
			if (hasUv && !hasSeparateUvIndex)
			{
				output.uvcoords.push_back(output.uvcoords[vertexIndex]);
			}
			vertexIndex = numVertex++;
			// THIS IS ADDED FOR VERTEX DEDUPLICATION
			if (keepTrackOfVertexDeduplications)
			{
				const auto firstadd = output.duplicatesMap.find(output.V[c]);
				const auto dupIdx = (firstadd == output.duplicatesMap.end()) ? numSplitVertices : firstadd->second;
				if (firstadd == output.duplicatesMap.end())
				{
					output.duplicatesMap.insert({ output.V[c],  dupIdx });
					numSplitVertices++;
				}
				output.duplicatesMap.insert({ vertexIndex,dupIdx });
			}
			addedVertices++;
		}
		M[vertexIndex] = true;
		auto curc = c;
		int lefm = curc;
		int rigm = curc;
		while (curc >= 0)
		{
			MC[curc] = true;
			if (manifoldVertex && curc >= 0)
				output.V[curc] = vertexIndex;
			if (curc >= 0 && output.O[output.n(curc)] < 0)
				lefm = curc;
			curc = output.n(output.O[output.n(curc)]);
			if (curc == c) break;
		}
		if (curc < 0)
		{
			curc = output.p(output.O[output.p(c)]);
			while (curc >= 0)
			{
				MC[curc] = true;
				if (manifoldVertex && curc >= 0)
					output.V[curc] = vertexIndex;
				if (curc >= 0 && output.O[output.p(curc)] < 0)
					rigm = curc;
				curc = output.p(output.O[output.p(curc)]);
				if (curc == c) break;
			}
		}
		// THIS IS ADDED FOR EDGE MERGING 
		// test appairing directly
		if (lefm != rigm && lefm > 0 && rigm > 0)
		{
			auto oln = output.O[output.n(lefm)];
			auto orp = output.O[output.p(rigm)];
			auto vl = output.V[output.p(lefm)];
			auto vr = output.V[output.n(rigm)];
			// same fan center V[c] same other edge vertex means opposites should be registered 
			if ((vl == vr) && (oln < 0) && (orp < 0))
				// TO CHECK when could we could reconnect in the loop partly ?
				matchedOpposites.push_back(std::pair(output.n(lefm), output.p(rigm)));
		}
	}

	// END OF CODE INSPIRED FROM DRACO
	//////////////////////////////////

	// THIS CODE IS ADDED FOR EDGE MERGING 
	for (const auto& opp : matchedOpposites)
	{
		auto oln = output.O[opp.first];
		auto orp = output.O[opp.second];
		auto vl = output.V[output.n(opp.first)];
		auto vr = output.V[output.p(opp.second)];
		if ((vl == vr) && (oln < 0) && (orp < 0))
		{
			output.O[opp.first] = opp.second;
			output.O[opp.second] = opp.first;
			pairedAfterManifoldSplit++;
		}
	}

	if (keepTrackOfVertexDeduplications)
		std::cout << "Manifold handling, split vtx= " << numSplitVertices << ", added vtx = " << addedVertices << ", paired = " << pairedAfterManifoldSplit << std::endl;
	else
		std::cout << "Manifold handling, added vtx = " << addedVertices << ", paired = " << pairedAfterManifoldSplit << std::endl;

	// uv analysis now, based on correct O table
	if (hasSeparateUvIndex) // and if uv index separate!!
	{
		MC.assign(output.V.size(), false); // resets corners marked
		// NOK we should replicate O from geo to split components and add index test for seams - then second pass to add missing indices
		for (c = 0; c < 3 * ntrigs; c++)
		{
			if (MC[c]) continue;
			const auto oppc = output.O[c];
			MC[c] = true;
			if (oppc >= 0)
			{
				const auto& i = output.TC[output.n(c)];
				const auto& j = output.TC[output.p(c)];
				const auto& k = output.TC[c];
				if ((i == j) || (i == k) || (j == k))
				{
					// degenerated // but should be disconsidered later also !!?
					std::cout << "!! DEGEN UV" << std::endl;
				}
				const auto& io = output.TC[output.n(oppc)];
				const auto& jo = output.TC[output.p(oppc)]; // pb if opp is denegerated no ?!!
				const bool isNotSeam = (i == jo) && (j == io);
				if (isNotSeam)
				{
					output.OTC[c] = oppc;
					output.OTC[oppc] = c;
				}
				MC[oppc] = true;
			}
		}

		MC.assign(output.V.size(), false); // resets corners marked
		M.assign(output.uvcoords.size(), false);
		auto numUVcoords = output.uvcoords.size();
		for (c = 0; c < 3 * ntrigs; c++)
		{
			bool manifoldUV = false;
			if (MC[c]) continue;
			auto uvIndex = output.TC[c];
			if (M[uvIndex])
			{
				// already visited - is manifold
				manifoldUV = true;
				M.push_back(false);
				// duplicate the uvcoord
				output.uvcoords.push_back(output.uvcoords[uvIndex]);
				uvIndex = numUVcoords++;
			}
			M[uvIndex] = true;
			auto curc = c;
			while (curc >= 0)
			{
				MC[curc] = true;
				if (manifoldUV && curc >= 0)
					output.TC[curc] = uvIndex;
				curc = output.n(output.OTC[output.n(curc)]);
				if (curc == c) break;
			}
			if (curc < 0)
			{
				curc = output.p(output.OTC[output.p(c)]);
				while (curc >= 0)
				{
					MC[curc] = true;
					if (manifoldUV && curc >= 0)
						output.TC[curc] = uvIndex;
					curc = output.p(output.OTC[output.p(curc)]);
					if (curc == c) break;
				}
			}
		}
	}

	return true;
}

//------------------------------------------------------------
void EBBasicEncoder::encode(const CTMesh& ovTable) {
	_ovTable = ovTable;
	cfg.intAttr = true;
	//cfg.posPred = EBConfig::PosPred::MPARA;
	//cfg.uvPred = EBConfig::UvPred::STRETCH;
	cfg.predCoder = EBConfig::ECName::DIRAC;
	cfg.topoCoder = EBConfig::ECName::DIRAC;

	int nbLoops = _ovTable.closeBoundaries(dummyVertices);
	if (nbLoops != 0) {
		std::cout << "  -> Detected " << nbLoops << " loops that were triangulated adding " << dummyVertices.size()
			<< " triangles" << std::endl;
	}
	if (!cfg.intAttr)quantize(dummyVertices.size()); // do not include dummy values in bbox computation

	numOfVertices = _ovTable.getPositionCount(); // pb is allocated after dummies inserted 
	numOfTriangles = _ovTable.getTriangleCount();
	numOfUVCoords = _ovTable.getUVCount();

	// Allocate memory for vertex array
	G_est.resize(numOfVertices);
	// Allocate memory for M and U tables
	M.resize(numOfVertices);	 // Table for marking visited vertices
	MI.assign(numOfVertices, -1);  // Table for marking visited vertices indices
	UF.resize(numOfTriangles, 0); // !! is a bool or use ids and -1 or some invalid init
	U.resize(numOfTriangles);  // Table for marking visited triangles
	MC.resize(numOfUVCoords);	 // Table for marking visited corners
	CornerVisited.resize(numOfTriangles * 3, -1);
	VertexToModeS.resize(numOfVertices);
	FirstVisitedCorner.resize(numOfVertices, -1);
	VertexToCorner.resize(numOfVertices);

	//init tables for marking visited vertices and triangles
	M.assign(numOfVertices, 0);	  // Table for marking visited vertices
	MI.assign(numOfVertices, -1);  // Table for marking visited vertices indices
	UF.resize(numOfTriangles, 0); // !! is a bool or use ids and -1 or some invalid init
	U.assign(numOfTriangles, 0);   // Table for marking visited triangles
	MC.assign(numOfUVCoords, 0);	  // Table for marking visited corners
	MGeo.resize(numOfVertices, -1);
	markCorners.resize(numOfTriangles * 3, 0);
	GeoToUV.resize(numOfTriangles * 3);

	// C - do the job, CC per CC

  // T id of the last symbol compressed so far
	T = 0;
	N = 0;
	ccCount = 0;
	posSkipDup = 0;
	int startHandle = 0;
	prevFaceId = -1;

	for (auto c = 0; c < 3 * numOfTriangles; ++c) {      // compress component
		if (!U[_ovTable.t(c)]) {                         // starts with an unvisited triangle

			ccStartCorners.push_back(c);
			startCompression(c);

			int size = oHandles.size() - startHandle;
			if (size != 0) {                              // we store only if non null
				oHandleSizes.push_back(ccCount);          // the index of the CC 
				oHandleSizes.push_back(oHandles.size());  // the size of the handle
				startHandle = oHandles.size();
			}
			ccProcessedEndIdx.push_back(processedCorners.size());
			ccCount++;
		}
	}

	// encode the per face attributes
	encodePerFaceAttributes();
}

//--------------
void EBBasicEncoder::startCompression(const int c)
{

	const auto& ov = _ovTable;
	const auto& G = _ovTable.positions;
	const auto& V = _ovTable.V;
	const auto& O = _ovTable.O;
	const auto& TC = _ovTable.TC;

	// estimate 1st  vertex
	encodeMainIndexAttributes(c, 0);
	if (ov.OTC.size()) {
		uvSepEncodeWithPrediction(c);
		MC[TC[c]] = 1;
		markCorners[c] = 1;
		GeoToUV[V[c]].push_back(TC[c]);
	}

	M[V[c]] = 1;
	MI[V[c]] = N++;
	MGeo[V[c]] = 1;

	//estimate third vertex and mark it as visited
	encodeMainIndexAttributes(ov.n(c), 1);
	if (ov.OTC.size()) {
		uvSepEncodeWithPrediction(ov.n(c));
		MC[TC[ov.n(c)]] = 1;
		markCorners[ov.n(c)] = 1;
		GeoToUV[V[ov.n(c)]].push_back(TC[ov.n(c)]);
	}
	M[V[ov.n(c)]] = 1;
	MI[V[ov.n(c)]] = N++;
	MGeo[V[ov.n(c)]] = 1;

	//estimate second vertex and mark it as visited
	encodeMainIndexAttributes(ov.p(c), 2);
	if (ov.OTC.size()) {
		uvSepEncodeWithPrediction(ov.p(c));
		MC[TC[ov.p(c)]] = 1;
		markCorners[ov.p(c)] = 1;
		GeoToUV[V[ov.p(c)]].push_back(TC[ov.p(c)]);
	}
	M[V[ov.p(c)]] = 1;
	MI[V[ov.p(c)]] = N++;
	MGeo[V[ov.p(c)]] = 1;

	processedCorners.push_back(c);

	MarkVisitedCorners(c, T);
	// paint the triangle 
	U[ov.t(c)] = 1; // mark the triangle as visited

	// traverse triangles incident on the first vertex
	int a = O[c];

	// we keep a count of number of triangles incident on the first corner
	int count = 1;

	//first traverse 'C' triangles 
	while (a != ov.p(O[ov.p(c)])) {

		// increment count for number of triangles incident on the first corner
		count++;

		// paint the triangle, increment # of triangles 
		U[ov.t(a)] = 1;
		T++;
		MarkVisitedCorners(a, T);
		// estimate next vertex and mark it as visited
		processedCorners.push_back(a);
		EncodeVertex(a, flag, mc, countnotC, true, false);//C
		flag = 1;
		mc = a;
		M[ov.V[a]] = 1;
		MI[ov.V[a]] = N++;

		// continue with the right neighbor 
		a = O[ov.n(a)];
	}

	// traverse 'R' triangle incident on first vertex 
	processedCorners.push_back(a);
	U[ov.t(a)] = 1;
	T++;
	count++;
	MarkVisitedCorners(a, T);
	EncodeVertex(a, flag, mc, countnotC, false, false);//R

	// Initializes the CLRES table
	// Append(I - 2) Cs and 1R to the beginning of the array
	// First write I-2 C's
	for (int i = 0; i < (count - 2); i++) {
		oClers.push_back('C');
	}
	// now write one R
	oClers.push_back('R');

	// Start CC compression
	CompressRec(O[ov.p(a)]);

	EncodeVertex(mc, flag, mc, countnotC, false, true);
}

//
void EBBasicEncoder::CompressRec(int c)
{
	const auto& ov = _ovTable;
	const auto& G = _ovTable.positions;
	const auto& V = _ovTable.V;
	const auto& O = _ovTable.O;

	//start traversal for triangle tree
	do
	{
		processedCorners.push_back(c);
		//mark the triangle as visited
		U[ov.t(c)] = 1;
		T++;

		bool handleR = CheckHandle(c, true); //check for handles from the right
		bool handleL = CheckHandle(c, false); //check for handles from the left

		//test whether tip vertex was visited
		if (M[V[c]] == 0)
		{
			//append encoding of C to clers
			oClers.push_back('C');
			MarkVisitedCorners(c, T);
			//estimate next vertex and mark it as visited
			EncodeVertex(c, flag, mc, countnotC, true, false);
			flag = 1;
			mc = c;
			M[V[c]] = 1;
			MI[V[c]] = N++;

			//continue with the right neighbor
			c = ov.r(c);
		}
		else
			//test whether right triangle was visited
			if (U[ov.t(ov.r(c))] > 0)
			{
				//test whether left triangle was visited
				if (U[ov.t(ov.l(c))] > 0)
				{
					//append code for E and pop
					oClers.push_back('E');
					MarkVisitedCorners(c, T);
					if ((!handleR) && (VertexToModeS[V[c]] > 1)) {
						FindCorner(ov.p(c), false);
					}
					if ((!handleL) && (VertexToModeS[V[ov.n(c)]] > 1)) {
						FindCorner(c, false);
					}
					EncodeVertex(c, flag, mc, countnotC, false, false);
					return;
				}
				else
				{
					//append code for R, move to left triangle
					oClers.push_back('R');
					MarkVisitedCorners(c, T);
					if ((!handleR) && (VertexToModeS[V[ov.p(c)]] > 1)) {
						FindCorner(c, true);
					}
					EncodeVertex(c, flag, mc, countnotC, false, false);
					c = ov.l(c);
				}
			}
			else
				//test whether left triangle was visited
				if (U[ov.t(ov.l(c))] > 0)
				{
					//append code for L, move to right triangle
					oClers.push_back('L');
					MarkVisitedCorners(c, T);
					if ((!handleL) && (VertexToModeS[V[ov.n(c)]] > 1)) {
						FindCorner(c, false);
					}
					EncodeVertex(c, flag, mc, countnotC, false, false);
					c = ov.r(c);
				}
				else
				{
					//store corner number in decompression, to support handles
					U[ov.t(c)] = T * 3 + 2;

					//append code for S
					oClers.push_back('S');
					FindVertex(c);
					MarkVisitedCorners(c, T);
					VertexToModeS[V[c]] += 1;
					EncodeVertex(c, flag, mc, countnotC, false, false);
					//recursive call to visit right branch first
					CompressRec(ov.r(c));

					//move to left triangle
					c = ov.l(c);

					//if the triangle to the left was visited, then  return
					if (U[ov.t(c)] > 0)
						return;
				}
	} while (true);

}

void EBBasicEncoder::EncodeVertex(int cur_corner, bool& flag, int mc, int& countnotC, bool isC, bool isEnd)
{
	const auto& V = _ovTable.V;
	const auto& ov = _ovTable;

	if (isEnd && ov.OTC.size()) {
		reconstructUV.push_back(cur_corner);
		if (!flag)
			goto LABEL_encodeUV;
	}

	if (flag) {
		if (!isC && !isEnd) countnotC++;
		if (isC || (countnotC == MAX_COUNT) || isEnd) {
			encodeMainIndexAttributes(mc, -1);
			if (ov.OTC.size()) {
			LABEL_encodeUV:
				std::vector<int> encodeCorner;
				UVseams(encodeCorner);
				for (auto corner : encodeCorner) {
					EncodeUVperVertex(corner);
				}
			}
			MGeo[V[mc]] = 1;
			flag = 0;
			countnotC = 0;
		}
	}
	if (!isEnd && ov.OTC.size())
		reconstructUV.push_back(cur_corner);
}

// we use triangles indices only and binary indication on direction, then 3T+1 or 3T+2 values
bool EBBasicEncoder::CheckHandle(const int c, bool isR)
{
	const auto& ov = _ovTable;

	//check for handles from the right
	if (isR && (U[ov.t(ov.O[ov.n(c)])] > 1))
	{
		//store opposite corners for handle triangles
		oHandles.push_back(U[ov.t(ov.O[ov.n(c)])]);
		oHandles.push_back(T * 3 + 1);
		return true;
	}

	//check for handles from the left
	auto isvaild = ov.t(ov.O[ov.p(c)]);
	if (isvaild >= 0) {
		if (!isR && (U[ov.t(ov.O[ov.p(c)])] > 1))
		{
			//store opposite corners for handle triangles
			oHandles.push_back(U[ov.t(ov.O[ov.p(c)])]);
			oHandles.push_back(T * 3 + 2);
			return true;
		}
	}
	return false;
}

void EBBasicEncoder::MarkVisitedCorners(const int c, const int T) {
	const auto& ov = _ovTable;
	const auto& V = _ovTable.V;
	const auto& O = _ovTable.O;

	std::vector<int> corners = { c,ov.n(c),ov.p(c) };
	for (int corner : corners) {
		CornerVisited[corner] = T;
		if (FirstVisitedCorner[V[corner]] == -1) {
			FirstVisitedCorner[V[corner]] = corner;
		}
		if ((CornerVisited[O[ov.p(corner)]] == -1) && (CornerVisited[O[ov.n(corner)]] == -1)) {
			if (VertexToCorner[V[corner]].size() < 5)  VertexToCorner[V[corner]].push_back(corner);
		}

	}
}

void EBBasicEncoder::FindVertex(int c) {
	const auto& ov = _ovTable;
	const auto& V = _ovTable.V;
	const auto& O = _ovTable.O;

	int p = ov.p(c);
	int count = 0;
	int FixedNum = 5;
	while ((V[p] != V[c]) && (count < FixedNum)) {//Find vertices and rotate up to a fixed number of times
		count++;
		while (CornerVisited[O[ov.n(p)]] != -1) {
			p = ov.n(O[ov.n(p)]);
		}
		p = ov.p(p);
	}
	if (V[p] != V[c]) {
		MarkingS.push_back(0);
		OrderBoundary.push_back(CornerVisited[FirstVisitedCorner[V[c]]]);
	}
	else {
		MarkingS.push_back(count);
	}
}

void EBBasicEncoder::FindCorner(int c, bool isR) {
	const auto& ov = _ovTable;
	const auto& V = _ovTable.V;
	const auto& O = _ovTable.O;

	int centerVertex = isR ? V[ov.p(c)] : V[ov.n(c)];
	for (int i = 0; i < VertexToCorner[centerVertex].size(); i++) {
		int b = isR ? ov.n(VertexToCorner[centerVertex][i]) : ov.p(VertexToCorner[centerVertex][i]);
		while (CornerVisited[O[b]] != -1) {
			if (c == b) {
				OrderS.push_back(i);
				return;
			}
			else {
				b = isR ? ov.p(O[b]) : ov.n(O[b]);
			}
		}
	}
	//out of range
	if (isR) OrderS.push_back(CornerVisited[O[ov.n(c)]]);
	else OrderS.push_back(CornerVisited[O[ov.p(c)]]);
	return;
}

//
void EBBasicEncoder::encodeMainIndexAttributes(const int c, const int v)
{
	const auto& V = _ovTable.V;
	const auto& G = _ovTable.positions;
	const auto& UV = _ovTable.uvcoords;
	const auto& OTC = _ovTable.OTC;
	const bool predictUVs = (UV.size() && !OTC.size()); // predict UVs in first pass if no separate index

	bool bypasspos = false;
	if (cfg.deduplicate)
	{
		// check for duplicated positions
		const auto dupIt = _ovTable.duplicatesMap.find(_ovTable.V[c]);
		if (dupIt != _ovTable.duplicatesMap.end())
		{
			isVertexDup.push_back(true);
			oDuplicateSplitVertexIdx.push_back(dupIt->second);
		}
		else
			isVertexDup.push_back(false);

		// early return if duplicate already coded
		if (dupIt != _ovTable.duplicatesMap.end())
		{
			if (processedDupIdx.find(dupIt->second) != processedDupIdx.end())
			{
				bypasspos = true; // no need to encode as already processed
				posSkipDup++;
			}
			else
				processedDupIdx.insert(dupIt->second);
		}
		// then use duplicate pos info to replicate the value when decoding      
	}

	// reindex the dummy vertives
	if (isCornerVertexDummy(c))
	{
		// reindexation is dependent on how we encode some values separately
		if (cfg.posPred != EBConfig::PosPred::MPARA)
			oDummies.push_back(oVertices.size());
		else
			oDummies.push_back(oVertices.size() + sVertices.size() + oDummies.size() + posSkipDup);
	}

	if (!bypasspos)
	{
		// positions
		switch (cfg.posPred) {
		case EBConfig::PosPred::NONE:
			oVertices.push_back(G[V[c]]);
			break;
		case EBConfig::PosPred::MPARA:
			posEncodeWithPrediction(c, v);
			break;
		}
		// UVCoords
		if (predictUVs) {
			switch (cfg.uvPred) {
			case EBConfig::UvPred::NONE:
				oUVCoords.push_back(UV[V[c]]);
				break;
			case EBConfig::UvPred::STRETCH:
				uvEncodeWithPrediction(c, v);
				break;
			}
		}
	}
	else {
		M[V[c]] = 1;
	}
}

void EBBasicEncoder::UVseams(std::vector<int>& encodeCorner)
{
	const auto& ov = _ovTable;
	const auto& V = _ovTable.V;
	const auto& TC = _ovTable.TC;
	const auto& UV = _ovTable.uvcoords;
	//const auto& OTC = _ovTable.OTC;

	for (int corner : reconstructUV) {
		const int corners[3] = { corner, ov.n(corner), ov.p(corner) };
		bool isDummy = isCornerVertexDummy(corners[0]) || isCornerVertexDummy(corners[1]) || isCornerVertexDummy(corners[2]);

		if (!isDummy) {
			for (int i = 0; i < 3; i++) {
				const int cur_corner = corners[i];
				if (markCorners[cur_corner]) continue;
				markCorners[cur_corner] = 1;
				bool newVertex = true;
				if (GeoToUV[V[cur_corner]].size() == 0) {
					GeoToUV[V[cur_corner]].push_back(TC[cur_corner]);
					encodeCorner.push_back(cur_corner);
				}
				else {
					for (int idx = 0; idx < GeoToUV[V[cur_corner]].size(); idx++) {
						if (TC[cur_corner] == GeoToUV[V[cur_corner]][idx]) {
							UVvertices.push_back(idx);
							newVertex = false;
							break;
						}
					}
					if (newVertex) {
						UVvertices.push_back(GeoToUV[V[cur_corner]].size());
						GeoToUV[V[cur_corner]].push_back(TC[cur_corner]);
						encodeCorner.push_back(cur_corner);
					}
				}
			}
		}
	}
	reconstructUV.clear();
}

void EBBasicEncoder::EncodeUVperVertex(const int cur_corner)
{
	const auto& ov = _ovTable;
	const auto& TC = _ovTable.TC;
	const auto& UV = _ovTable.uvcoords;

	switch (cfg.uvPred) {
	case EBConfig::UvPred::NONE:
		oUVCoords.push_back(UV[TC[cur_corner]]);
		break;
	case EBConfig::UvPred::STRETCH:
		uvSepEncodeWithPrediction(cur_corner);
		break;
	}
	MC[TC[cur_corner]] = 1;
}
//
void EBBasicEncoder::uvSepEncodeWithPrediction(const int c) {
	// add check opposite decoded and no seam ? -> then no need to send orientation but not important
	auto& OV = _ovTable;
	auto& OTC = _ovTable.OTC;
	auto& O = _ovTable.O;
	auto& UV = _ovTable.uvcoords;
	auto& TC = _ovTable.TC;
	auto& V = _ovTable.V;
	auto& G = _ovTable.positions;
	bool hasUVn = TC[OV.n(c)] >= 0 && MC[TC[OV.n(c)]];
	bool hasUVp = TC[OV.p(c)] >= 0 && MC[TC[OV.p(c)]];
	int predC = c;
	int minn = (hasUVn)+(hasUVp);

	// selection of the triangle used for prediction
	if (!hasUVn || !hasUVp)
	{
		auto altC = c;
		//n方向转，保证n方向已遍历，且不遇到边界
		while ((markCorners[OV.O[OV.n(altC)]]) && (TC[OV.n(O[OV.n(altC)])] == TC[c]))
		{
			altC = OV.n(O[OV.n(altC)]);
			if (altC == c) break;
			bool hasUVna = TC[OV.n(altC)] >= 0 && MC[TC[OV.n(altC)]];
			bool hasUVpa = TC[OV.p(altC)] >= 0 && MC[TC[OV.p(altC)]];
			int curn = (hasUVna)+(hasUVpa);
			if (curn > minn)
			{
				predC = altC; minn = curn;
				hasUVn = hasUVna; hasUVp = hasUVpa;
				if (minn == 2) break;
			}
		}
	}

	if (!hasUVn && !hasUVp)                                         // start point, store as global coord
	{   // use a separate table for start and dummy uv coords => less unique symbols for entropy coding
		// this introduces a shift to be handled when decoding as no related oUVCoords.push_back
		sUVCoords.push_back(UV[TC[predC]]);
	}
	else if (!hasUVn)                                               // cannot predict, use delta
		oUVCoords.push_back(UV[TC[predC]] - UV[TC[OV.p(predC)]]);
	else if (!hasUVp)                                               // cannot predict, use delta
		oUVCoords.push_back(UV[TC[predC]] - UV[TC[OV.n(predC)]]);
	else {
		int  count = 0;
		int  altC = predC;
		Vec2 predUV(0, 0);
		bool first = true;
		DVec2 firstestUV(0, 0);
		bool flag = false;
		do {
			Vec2 estUV(0, 0);
			if ((TC[OV.p(altC)] >= 0) && (TC[OV.n(altC)] >= 0) &&
				(MC[TC[OV.p(altC)]] > 0) && (MC[TC[OV.n(altC)]] > 0)) {
				predictUV(altC, estUV, firstestUV, TC, false, first);
				predUV += estUV;
				++count;
			}
			if ((markCorners[OV.O[OV.n(altC)]]) && (TC[OV.n(O[OV.n(altC)])] == TC[c])) {
				altC = OV.n(O[OV.n(altC)]);
			}
			else {
				break;
			}
			first = false;
		} while ((altC != c) && (U[OV.t(altC)] > 0));

		if (count > 0) {
			predUV = round(predUV / float(count));
			oUVCoords.push_back(UV[TC[predC]] - round(predUV));

		}
	}

}


void EBBasicEncoder::uvEncodeWithPrediction(const int c, const int v) {
	auto& OV = _ovTable;
	auto& V = _ovTable.V;
	auto& O = _ovTable.O;
	auto& G = _ovTable.positions;
	auto& UV = _ovTable.uvcoords;

	// use a separate table for start and dummy uv coords => less unique symbols for entopy coding
	if ((v == 0) || isCornerVertexDummy(c)) {
		if (v == 0) sUVCoords.push_back(UV[V[c]]);  // start point, store as global coordinate
		// this introduces a shift to be handled when decoding as no related oUVCoords.push_back exist
		return;
	}
	// switch on vertex index. case 0 already handled with dummies
	switch (v) {
	case 1:  // delta,
	case 2:  // delta,
		oUVCoords.push_back(UV[V[c]] - UV[V[OV.p(c)]]);
		break;
	default:  // parallelogram
		bool prevIsDummy = isCornerVertexDummy(OV.p(c));
		bool nextIsDummy = isCornerVertexDummy(OV.n(c));
		bool predWithDummies = nextIsDummy || prevIsDummy;
		if (predWithDummies) {
			int       count = 0;
			bool      last = false;
			int       altC = c;
			Vec3 predPos(0.0, 0.0, 0.0);

			do  // loop through corners attached to the current vertex
			{
				if (count >= 1) break;  // no multiple predictions, stop on first corner found
				if ((c != altC)
					&& isCornerVertexDummy(
						altC)) {  // stop after looping in both directions or if a complete turn achieved
					if (last) break;
					altC = c;
					last = true;
				}
				// ensure that p.n from altC with same V[altC] are already decoded and are not dummies
				else if (((!isCornerVertexDummy(OV.p(altC))) && (!isCornerVertexDummy(OV.n(altC))))
					&& ((MGeo[V[OV.p(altC)]] > 0) && (MGeo[V[OV.n(altC)]] > 0))) {
					Vec2  estUV(0, 0);
					DVec2 firstestUV(0, 0);
					predictUV(altC, estUV, firstestUV, V, true, true, prevIsDummy);
					oUVCoords.push_back(UV[V[c]] - round(estUV));
					++count;
				}
				if (last) {
					if (O[OV.n(altC)] > 0) {
						altC = OV.n(O[OV.n(altC)]);
					}
					else {
						break;
					}
				}
				else {
					if (O[OV.p(altC)] > 0) {
						altC = OV.p(O[OV.p(altC)]);
					}
					else {
						break;
					}
				}
			} while ((altC != c) && (U[OV.t(altC)] > 0));
			if (count == 0)  // no corner found
			{
				Vec2  predUV = prevIsDummy ? UV[V[OV.n(c)]] : UV[V[OV.p(c)]];
				const auto resUV = UV[V[c]] - predUV;
				oUVCoords.push_back(resUV);
				//std::cout << mycount << " no corner found " << std::endl;
				//mycount++;
			}
		}
		else {  //without dummy vertex
			int        count = 0;
			int        altC = c;
			Vec2  predUV(0, 0);
			bool       first = true;
			DVec2 firstestUV(0, 0);

			do {
				Vec2 estUV(0, 0);
				if (((!isCornerVertexDummy(OV.p(altC))) && (!isCornerVertexDummy(OV.n(altC))))
					&& ((MGeo[V[OV.p(altC)]] > 0) && (MGeo[V[OV.n(altC)]] > 0))
					&& (U[OV.t(altC)] > 0)) {
					predictUV(altC, estUV, firstestUV, V, false, first);
					predUV += estUV;
					++count;
				}
				altC = OV.n(O[OV.n(altC)]);
				first = false;
			} while ((altC != c) && (U[OV.t(altC)] > 0));
			if (count > 0) {
				predUV = round(predUV / float(count));
				oUVCoords.push_back(UV[V[c]] - predUV);
			}
		}
		break;
	}  // end of switch
}


void EBBasicEncoder::encodeSeparateIndexAttributes()
{

	const auto& ov = _ovTable;

	if (ov.OTC.size()) // if hasUV and separate table
	{
		std::vector<int> uvCcStartCorners; // extended set of start corners
		auto startPcIdx = 0;               // start processed corner index
		// work CC per CC
		for (auto ccIdx = 0; ccIdx < ccProcessedEndIdx.size(); ++ccIdx) {
			// init extended set of start corners for the CC
			uvCcStartCorners.push_back(ccStartCorners[ccIdx]);
			// here we should have the list of the processed corners and be able to define seams
			for (int pcIdx = startPcIdx; pcIdx < ccProcessedEndIdx[ccIdx]; ++pcIdx)
			{
				auto corner = processedCorners[pcIdx];
				const int corners[3] = { corner, ov.n(corner), ov.p(corner) };

				for (int i = 0; i < 3; ++i) {
					const int cur_corner = corners[i];
					const int opp_corner = ov.O[cur_corner];
					// no explicit seams on boundary edges
					if (ov.OTC[cur_corner] < -2) continue;
					const bool is_seam = ov.OTC[cur_corner] == -2;

					const int updval = is_seam ? -3 : -4; // used to identify seams when predicting uvs
					_ovTable.OTC[cur_corner] = updval;
					_ovTable.OTC[opp_corner] = updval;
				}
			}
			//
			startPcIdx = ccProcessedEndIdx[ccIdx];
		}

		const auto& TC = _ovTable.TC;
		const auto& UV = _ovTable.uvcoords;

		for (auto corner : processedCorners)
		{
			const int corners[3] = { corner, ov.n(corner), ov.p(corner) };
			for (int i = 0; i < 3; ++i) {
				const int cur_corner = corners[i];

				if ((TC[cur_corner] < 0) || MC[TC[cur_corner]] > 0) continue;

				switch (cfg.uvPred) {
				case EBConfig::UvPred::NONE:
					oUVCoords.push_back(UV[TC[cur_corner]]);
					break;
				case EBConfig::UvPred::STRETCH:
					uvSepEncodeWithPrediction(cur_corner);
					break;
				}
				MC[TC[cur_corner]] = 1;

			}
		}

	}
}

void EBBasicEncoder::encodePerFaceAttributes(void)
{

	const auto& ov = _ovTable;

	if (ov.ids.size()) // has face ids
	{
		for (auto corner : processedCorners)
		{
			const int corners[3] = { corner, ov.n(corner), ov.p(corner) };
			// check if the face contains no virtual vertices 
			bool realFace = true;
			for (int i = 0; i < 3; ++i)
				realFace &= !isCornerVertexDummy(corners[i]);
			if (realFace)
			{
				const int tri = ov.t(corner);
				//auto prev = oFids.size() ? *oFids.crbegin() : -1;
				auto curFaceID = ov.ids[tri];
				// store a boolean values checking for equallity between successive values
				oFidsIdIsDifferent.push_back(curFaceID == prevFaceId);
				// if the id associated to the current face is equal
				// to the previously encoded value, nothing to do
				if (curFaceID != prevFaceId)
				{
					// check if the 3 adjacent faces (through opposites) have already been encoded
					bool decodedFacing = UF[ov.t(ov.O[corners[0]])];
					bool decodedRight = UF[ov.t(ov.O[corners[1]])];
					bool decodedLeft = UF[ov.t(ov.O[corners[2]])];
					// if already encoded, retreive corresponding ids
					int faceIdFacing = decodedFacing ? ov.ids[ov.t(ov.O[corners[0]])] : -1;
					int faceIdRight = decodedRight ? ov.ids[ov.t(ov.O[corners[1]])] : -1;
					int faceIdLeft = decodedLeft ? ov.ids[ov.t(ov.O[corners[2]])] : -1;
					// starting from each of the adjacent triangles
					// (sharing one edge with the triangle we are encoding)
					for (auto k = 0; k < 3; k++)
					{
						// we will potentially update the "decoded" (decodable) status and related id
						// for each of the 3 reference triangles
						auto dec = (k == 0) ? decodedRight : ((k == 1) ? decodedLeft : decodedFacing);
						if (!dec)
						{
							// initialise a starting "rotating corner" as a corner of the non encoded
							// adjacent triangle (R for k==0, L if k==1, F if k==2) 
							auto rc = ov.O[corners[(k + 1) % 3]];
							// then start looping through adjacent triangles, swinging around a first 
							// corner shared with the triangle we are encoding
							rc = ov.O[ov.n(rc)];
							// stopping if an encoded triangle is found, or if the analyzed face is one of 
							// the 3 original R,L,F triangles
							while (rc != ov.p(ov.O[corners[(k) % 3]]) && !UF[ov.t(rc)])
							{
								rc = ov.O[ov.n(rc)];
							}
							if (!UF[ov.t(rc)])
							{
								// if no encoded face found, then swing around the other shared corners
								rc = ov.O[corners[(k + 1) % 3]];
								rc = ov.O[ov.p(rc)];
								while (rc != ov.n(ov.O[corners[(k + 2) % 3]]) && !UF[ov.t(rc)])
								{
									rc = ov.O[ov.p(rc)];
								}
							}
							auto newDecoded = UF[ov.t(rc)] ? ov.ids[ov.t(rc)] : -1;
							// if an already encoded face is found during the procedure, then update
							// the corresponding "decoded" (can be decoded) status, and Id value 
							if (newDecoded >= 0) {
								if (k == 0) {
									decodedRight = true;
									faceIdRight = newDecoded;
								}
								else if (k == 1) {
									decodedLeft = true;
									faceIdLeft = newDecoded;
								}
								else
								{
									decodedFacing = true;
									faceIdFacing = newDecoded;
								}
							}
						}

					}

					if (decodedRight)
						oFaceIdIsRight.push_back(faceIdRight == curFaceID);
					if (!decodedRight || (faceIdRight != curFaceID))
					{
						if ((decodedLeft) && (faceIdLeft != faceIdRight))
							oFaceIdIsLeft.push_back(faceIdLeft == curFaceID);
						if (!decodedLeft || (faceIdLeft != curFaceID))
						{
							if ((decodedFacing) && (faceIdFacing != faceIdRight) && (faceIdFacing != faceIdLeft))
								oFaceIdIsFacing.push_back(faceIdFacing == curFaceID);
							if (!decodedFacing || (faceIdFacing != curFaceID))
								oNotPredictedFaceId.push_back(curFaceID);
						}
					}
				}
				UF[tri] = 1; // mark the face as encoded
				prevFaceId = curFaceID;
			}
		}
	}
}

//
void EBBasicEncoder::posEncodeWithPrediction(const int c, const int v)
{
	const auto MAX_PARALLELOGRAMS = 6;
	const auto& OV = _ovTable;
	const auto& V = _ovTable.V;                 // NO CC SHIFTING
	const auto& O = _ovTable.O;                 // NO CC SHIFTING
	const auto& G = _ovTable.positions;         // NO CC SHIFTING
	// use a separate table for start and dummy vertices => less unique symbols for entropy coding
	if ((v == 0) || isCornerVertexDummy(c))
	{
		if (v == 0)
			sVertices.push_back(G[V[c]]);                     // start point, store as global coordinate
		M[V[c]] = 1; // redundant if no post traversal
		return;
	}

	switch (v) {                                              // case 0 already handled along with dummies
	case 1:                                                   // store delta, 
	case 2:                                                   // store delta, 
		oVertices.push_back(G[V[c]] - G[V[OV.p(c)]]); break;
	default:                                                  // store parallelogram estimation
		bool prevIsDummy = isCornerVertexDummy(OV.p(c));
		// search for some parallelogram estimations around the vertex of the corner
		int  count = 0;
		int  altC = c;
		DVec3 predPos(0, 0, 0);                       // the predicted position
		do                                                // loop through corners attached to the current vertex 
		{
			if (count >= MAX_PARALLELOGRAMS) break;
			if (((!isCornerVertexDummy(O[altC])) &&
				(!isCornerVertexDummy(OV.p(altC))) &&
				(!isCornerVertexDummy(OV.n(altC)))) &&
				((MGeo[V[O[altC]]] > 0) && (MGeo[V[OV.p(altC)]] > 0) && (MGeo[V[OV.n(altC)]] > 0)) &&
				(U[OV.t(altC)] > 0) && (U[OV.t(O[altC])] > 0))
			{
				// parallelogram prediction estG = prevG + nextG - oppoGd
				DVec3 estG = G[V[OV.p(altC)]] + G[V[OV.n(altC)]] - G[V[O[altC]]];
				predPos += estG;                      // accumulate parallelogram predictions
				++count;
			}

			altC = OV.n(O[OV.n(altC)]);
		} while ((altC != c) && (U[OV.t(altC)] > 0) && (U[OV.t(O[altC])] > 0));
		
		if (count > 0)                                             // use parallelogram prediction when possible
			predPos = round(predPos / double(count));      // divide and round each component of vector predPos
		else                                                       // or fallback to delta with available values
			// G[V[OV.n(c)]] cannot be dummy if prevIsDummy and is necessarly marked
			predPos = prevIsDummy ? G[V[OV.n(c)]] : G[V[OV.p(c)]];
		DVec3 pos = G[V[c]];
		DVec3 pred = predPos;
		auto oVertices0 = pos - pred;
		//oVertices.push_back(G[V[c]] - predPos);  
		oVertices.push_back(oVertices0);    // store the residual = position - predicted
	}                                              // end
	M[V[c]] = 1; // redundant if no post traversal
}

void EBBasicEncoder::predictUV(const int               c,
	Vec2& predUV,
	DVec2& firstpredUV,
	const std::vector<int>& indices,
	bool                    predWithDummies,
	bool                    first,
	bool                    prevIsDummy) {
	const auto& OV = _ovTable;
	const auto& V = _ovTable.V;
	const auto& G = _ovTable.positions;
	const auto& UV = _ovTable.uvcoords;
	const auto& IDX = indices;
	const auto& O = _ovTable.O;
	const auto& ov = _ovTable;

	// we do not accumulate uv predictions, stop on first
	DVec2 uvPrev = UV[IDX[OV.p(c)]];
	DVec2 uvNext = UV[IDX[OV.n(c)]];
	DVec2 uvCurr = UV[IDX[c]];
	DVec3 gPrev = G[V[OV.p(c)]];
	DVec3 gNext = G[V[OV.n(c)]];
	DVec3 gCurr = G[V[c]];
	DVec3 gNgP = gPrev - gNext;
	DVec3 gNgC = gCurr - gNext;
	DVec2 uvNuvP = uvPrev - uvNext;
	double     gNgP_dot_gNgC = dotDVec3(gNgP, gNgC);
	double     d2_gNgP =dotDVec3(gNgP, gNgP);
	if (d2_gNgP > 0) {
		DVec2       uvProj = uvNext + uvNuvP * (gNgP_dot_gNgC / d2_gNgP);
		DVec3       gProj = gNext + gNgP * (gNgP_dot_gNgC / d2_gNgP);
		double           d2_gProj_gCurr = dotDVec3(gCurr - gProj, gCurr - gProj);
		const DVec2 uvProjuvCurr = DVec2(uvNuvP.y, -uvNuvP.x) * std::sqrt(d2_gProj_gCurr / d2_gNgP);
		DVec2       predUV0(uvProj + uvProjuvCurr);
		DVec2       predUV1(uvProj - uvProjuvCurr);
		if (first) {
			//the first triangle
			bool useOpp = false;
			bool flag = false;
			if (ov.OTC.size()) {
				// if hasUV and separate table
				if (IDX[O[c]] >= 0) {
					if ((markCorners[O[c]]) && (MC[IDX[O[c]]] > 0)) {
						flag = true;
					}
				}

			}
			else {
				if (IDX[O[c]] >= 0) {
					if ((U[OV.t(O[c])] > 0) && (MGeo[IDX[O[c]]] > 0) && (!isCornerVertexDummy(O[c]))) {
						flag = true;
					}
				}

			}
			if (flag) {
				DVec2 uvOpp = UV[IDX[O[c]]];
				float      triangleArea_o =
					abs(0.5
						* (uvNext[0] * uvPrev[1] + uvPrev[0] * uvOpp[1] + uvOpp[0] * uvNext[1] - uvNext[0] * uvOpp[1]
							- uvPrev[0] * uvNext[1] - uvOpp[0] * uvPrev[1]));
				if (triangleArea_o < DBL_EPSILON) {
					//If the texture triangle is a degenerate triangle, do not use opposite corner
					useOpp = false;
				}
				else {
					useOpp = true;
				}
			}
			if (useOpp) {
				DVec2 uvOpp = UV[IDX[O[c]]];
				if (length(uvOpp - predUV0) < length(uvOpp - predUV1)) {
					predUV = predUV1;
				}
				else {
					predUV = predUV0;
				}
			}
			else {
				bool orientation = length(uvCurr - predUV0) < length(uvCurr - predUV1);
				predUV.x = std::round(orientation ? predUV0.x : predUV1.x);
				predUV.y = std::round(orientation ? predUV0.y : predUV1.y);
				Vec2 resUV = UV[IDX[c]] - predUV;
				orientations.push_back(orientation);
			}
			firstpredUV = predUV;
		}
		else {
			if (length(firstpredUV - predUV0) < length(firstpredUV - predUV1)) {
				predUV = predUV0;
			}
			else {
				predUV = predUV1;
			}
		}
	}
	else {
		if (predWithDummies)  // if next or prev corner is a dummy point
		{
			predUV = prevIsDummy ? UV[IDX[OV.n(c)]] : UV[IDX[OV.p(c)]];
		}
		else  // else average the two predictions
		{
			predUV = round((UV[IDX[OV.n(c)]] + UV[IDX[OV.p(c)]]) / 2.0f);
		}
		Vec2 resUV = UV[IDX[c]] - predUV;
	}
}

//============================================================================

void PrintOptions(const draco::PointCloud& pc, const encoderDracoParams& options) {
    printf("Encoder options:\n");
    printf("  Compression level = %d\n", options.compression_level);
    if (options.pos_quantization_bits == 0) {
        printf("  Positions: No quantization\n");
    }
    else {
        printf("  Positions: Quantization = %d bits\n",
            options.pos_quantization_bits);
    }

    if (pc.GetNamedAttributeId(draco::GeometryAttribute::TEX_COORD) >= 0) {
        if (options.tex_coords_quantization_bits == 0) {
            printf("  Texture coordinates: No quantization\n");
        }
        else {
            printf("  Texture coordinates: Quantization = %d bits\n",
                options.tex_coords_quantization_bits);
        }
    }
    else if (options.tex_coords_deleted) {
        printf("  Texture coordinates: Skipped\n");
    }

    if (pc.GetNamedAttributeId(draco::GeometryAttribute::NORMAL) >= 0) {
        if (options.normals_quantization_bits == 0) {
            printf("  Normals: No quantization\n");
        }
        else {
            printf("  Normals: Quantization = %d bits\n",
                options.normals_quantization_bits);
        }
    }
    else if (options.normals_deleted) {
        printf("  Normals: Skipped\n");
    }

    if (pc.GetNamedAttributeId(draco::GeometryAttribute::GENERIC) >= 0) {
        if (options.generic_quantization_bits == 0) {
            printf("  Generic: No quantization\n");
        }
        else {
            printf("  Generic: Quantization = %d bits\n",
                options.generic_quantization_bits);
        }
    }
    else if (options.generic_deleted) {
        printf("  Generic: Skipped\n");
    }
    printf("\n");
}

bool EncodePointCloudToFile(const draco::PointCloud& pc, const std::string& file,
							draco::ExpertEncoder* encoder) {
    draco::CycleTimer timer;
    // Encode the geometry.
    draco::EncoderBuffer buffer;
    timer.Start();
    const draco::Status status = encoder->EncodeToBuffer(&buffer);
    if (!status.ok()) {
        printf("Failed to encode the point cloud.\n");
        printf("%s\n", status.error_msg());
        return false;
    }
    timer.Stop();
    // Save the encoded geometry into a file.
    if (!draco::WriteBufferToFile(buffer.data(), buffer.size(), file)) {
        printf("Failed to write the output file.\n");
        return false;
    }
    printf("Encoded point cloud saved to %s (%" PRId64 " ms to encode).\n",
        file.c_str(), timer.GetInMs());
    printf("\nEncoded size = %zu bytes\n\n", buffer.size());
    return true;
}

bool EncodeMeshToFile(const draco::Mesh& mesh, const std::string& file,
					  draco::ExpertEncoder* encoder) {
    draco::CycleTimer timer;
    // Encode the geometry.
    draco::EncoderBuffer buffer;
    timer.Start();
    const draco::Status status = encoder->EncodeToBuffer(&buffer);
    if (!status.ok()) {
        printf("Failed to encode the mesh.\n");
        printf("%s\n", status.error_msg());
        return false;
    }
    timer.Stop();
    // Save the encoded geometry into a file.
    if (!draco::WriteBufferToFile(buffer.data(), buffer.size(), file)) {
        printf("Failed to create the output file.\n");
        return false;
    }
    printf("Encoded mesh saved to %s (%" PRId64 " ms to encode).\n", file.c_str(),
        timer.GetInMs());
    printf("\nEncoded size = %zu bytes\n\n", buffer.size());
    return true;
}

int ReturnErroren(const draco::Status& status) {
	printf("Failed to decode the input file %s\n", status.error_msg());
	return -1;
}

bool mcemEncoder::encodeDracoFile(encoderDracoParams& options, TriMesh<MeshType>& reconMesh) {
    std::unique_ptr<draco::PointCloud> pc;
    draco::Mesh* mesh = nullptr;
    if (!options.is_point_cloud) {
        draco::Options load_options;
        load_options.SetBool("use_metadata", options.use_metadata);
        load_options.SetBool("preserve_polygons", options.preserve_polygons);
        auto maybe_mesh = draco::ReadMeshFromFile(options.input, load_options);
        if (!maybe_mesh.ok()) {
            printf("Failed loading the input mesh: %s.\n",
                maybe_mesh.status().error_msg());
            return false;
        }
        mesh = maybe_mesh.value().get();
        pc = std::move(maybe_mesh).value();
    }
    else {
        auto maybe_pc = draco::ReadPointCloudFromFile(options.input);
        if (!maybe_pc.ok()) {
            printf("Failed loading the input point cloud: %s.\n",
                maybe_pc.status().error_msg());
            return false;
        }
        pc = std::move(maybe_pc).value();
    }

    if (options.pos_quantization_bits < 0) {
        printf("Error: Position attribute cannot be skipped.\n");
        return false;
    }

    // Delete attributes if needed. This needs to happen before we set any
    // quantization settings.
    if (options.tex_coords_quantization_bits < 0) {
        if (pc->NumNamedAttributes(draco::GeometryAttribute::TEX_COORD) > 0) {
            options.tex_coords_deleted = true;
        }
        while (pc->NumNamedAttributes(draco::GeometryAttribute::TEX_COORD) > 0) {
            pc->DeleteAttribute(
                pc->GetNamedAttributeId(draco::GeometryAttribute::TEX_COORD, 0));
        }
    }
    if (options.normals_quantization_bits < 0) {
        if (pc->NumNamedAttributes(draco::GeometryAttribute::NORMAL) > 0) {
            options.normals_deleted = true;
        }
        while (pc->NumNamedAttributes(draco::GeometryAttribute::NORMAL) > 0) {
            pc->DeleteAttribute(
                pc->GetNamedAttributeId(draco::GeometryAttribute::NORMAL, 0));
        }
    }
    if (options.generic_quantization_bits < 0) {
        if (pc->NumNamedAttributes(draco::GeometryAttribute::GENERIC) > 0) {
            options.generic_deleted = true;
        }
        while (pc->NumNamedAttributes(draco::GeometryAttribute::GENERIC) > 0) {
            pc->DeleteAttribute(
                pc->GetNamedAttributeId(draco::GeometryAttribute::GENERIC, 0));
        }
    }
#ifdef DRACO_ATTRIBUTE_INDICES_DEDUPLICATION_SUPPORTED
    // If any attribute has been deleted, run deduplication of point indices again
    // as some points can be possibly combined.
    if (options.tex_coords_deleted || options.normals_deleted ||
        options.generic_deleted) {
        pc->DeduplicatePointIds();
    }
#endif

    // Convert compression level to speed (that 0 = slowest, 10 = fastest).
    const int speed = 10 - options.compression_level;

    draco::Encoder encoder;
    // Setup encoder options.
    if (options.pos_quantization_bits > 0) {
        encoder.SetAttributeQuantization(draco::GeometryAttribute::POSITION,
            options.pos_quantization_bits);
    }
    if (options.tex_coords_quantization_bits > 0) {
        encoder.SetAttributeQuantization(draco::GeometryAttribute::TEX_COORD,
            options.tex_coords_quantization_bits);
    }
    if (options.normals_quantization_bits > 0) {
        encoder.SetAttributeQuantization(draco::GeometryAttribute::NORMAL,
            options.normals_quantization_bits);
    }
    if (options.generic_quantization_bits > 0) {
        encoder.SetAttributeQuantization(draco::GeometryAttribute::GENERIC,
            options.generic_quantization_bits);
    }
    encoder.SetSpeedOptions(speed, speed);

    if (options.output.empty()) {
        // Create a default output file by attaching .drc to the input file name.
        options.output = options.input + ".drc";
    }

    PrintOptions(*pc, options);

    const bool input_is_mesh = mesh && mesh->num_faces() > 0;

    // Convert to ExpertEncoder that allows us to set per-attribute options.
    std::unique_ptr<draco::ExpertEncoder> expert_encoder;
    if (input_is_mesh) {
        expert_encoder.reset(new draco::ExpertEncoder(*mesh));
    }
    else {
        expert_encoder.reset(new draco::ExpertEncoder(*pc));
    }
    expert_encoder->Reset(encoder.CreateExpertEncoderOptions(*pc));

    // Check if there is an attribute that stores polygon edges. If so, we disable
    // the default prediction scheme for the attribute as it actually makes the
    // compression worse.
    const int poly_att_id =
        pc->GetAttributeIdByMetadataEntry("name", "added_edges");
    if (poly_att_id != -1) {
        expert_encoder->SetAttributePredictionScheme(
            poly_att_id, draco::PredictionSchemeMethod::PREDICTION_NONE);
    }

	bool ret = false;

    if (input_is_mesh) {
        ret = EncodeMeshToFile(*mesh, options.output, expert_encoder.get());
    }
    else {
        ret = EncodePointCloudToFile(*pc, options.output, expert_encoder.get());
    }

    if (ret && options.compression_level < 10) {
        printf(
            "For better compression, increase the compression level up to '-cl 10' "
            ".\n\n");
    }

	// draco decoder
	std::vector<char> data;
	if (!draco::ReadFileToBuffer(options.output, &data)) {
		printf("Failed opening the input file.\n");
		return -1;
	}
	draco::DecoderBuffer buffer;
	buffer.Init(data.data(), data.size());
	// Decode the input data into a geometry.
	auto type_statusor = draco::Decoder::GetEncodedGeometryType(&buffer);
	if (!type_statusor.ok()) {
		return ReturnErroren(type_statusor.status());
	}
	const draco::EncodedGeometryType geom_type = type_statusor.value();
	if (geom_type == draco::TRIANGULAR_MESH) {
		draco::Decoder decoder;
		auto statusor = decoder.DecodeMeshFromBuffer(&buffer);
		if (!statusor.ok()) {
			return ReturnErroren(statusor.status());
		}
		std::unique_ptr<draco::Mesh> in_mesh = std::move(statusor).value();
		std::unique_ptr<draco::Mesh> decmesh = std::move(statusor).value();
		if (in_mesh) {
			mesh = in_mesh.get();
			pc = std::move(in_mesh);
		}
		// reconMesh
		convert(*mesh, reconMesh);
	}
	else if (geom_type == draco::POINT_CLOUD) {
		// Failed to decode it as mesh, so let's try to decode it as a point cloud.
		draco::Decoder decoder;
		auto statusor = decoder.DecodePointCloudFromBuffer(&buffer);
		if (!statusor.ok()) {
			return ReturnErroren(statusor.status());
		}
		pc = std::move(statusor).value();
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
	else {
		printf("Invalid output file extension. Use .obj .ply or .stl.\n");
		return -1;
	}

	return 0;
}

bool mcemEncoder::encodeDraco(TriMesh<MeshType>&           baseMesh,
								TriMesh<MeshType>&         reconMesh,
								std::vector<char>&         bitstream,
								encoderDracoParams&		   params) {
	draco::Mesh meshDraco;
	convert(baseMesh, meshDraco, params.input_pos_bitdepth);

	draco::Encoder encoder;
	encoder.SetSpeedOptions(10 - params.compression_level, 10 - params.compression_level);
	encoder.SetEncodingMethod(draco::MeshEncoderMethod::MESH_EDGEBREAKER_ENCODING);
	encoder.SetAttributeQuantization(draco::GeometryAttribute::POSITION, params.pos_quantization_bits);
	encoder.SetAttributeQuantization(draco::GeometryAttribute::TEX_COORD, params.tex_coords_quantization_bits);
	if (params.normals_quantization_bits > 0) {
		encoder.SetAttributeQuantization(draco::GeometryAttribute::NORMAL, params.normals_quantization_bits);
	}

	draco::EncoderBuffer encBuffer;
	const draco::Status status = encoder.EncodeMeshToBuffer(meshDraco, &encBuffer);
	if (!status.ok()) {
		printf("Draco Failed to encode the mesh: %s\n", status.error_msg());
		exit(-1);
	}
	// printf("EncodeMeshToBuffer => buffer size = %zu \n", encBuffer.size());
	fflush(stdout);
	bitstream.resize(encBuffer.size());
	std::copy(encBuffer.data(), encBuffer.data() + encBuffer.size(), bitstream.data());

	// reconMesh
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

//-----------------------------------------------
bool mcemEncoder::encodeDracoOptimized(TriMesh<MeshType>& baseMesh,
	TriMesh<MeshType>& reconMesh,
	std::vector<char>& bitstream,
	ofstream& bitstreamFile,
	encoderDracoParams& params) {
	draco::Model meshDracoOpt;
	convertOptimized(baseMesh, meshDracoOpt);
	auto start = std::chrono::steady_clock::now();
	//start encode
	draco::CTMesh ovTable;
	bool deduplicate = false;
	ModelConverter::convertModelToCTMesh(meshDracoOpt, ovTable, deduplicate);
	draco::EBBasicEncoder encoder;
	encoder.setQuantizationBits(params.pos_quantization_bits,
		params.tex_coords_quantization_bits);
	encoder.encode(ovTable);

	Bitstream bs;
	serialized(encoder, bs);
	bitstream.resize(bs.size());
	std::memcpy(bitstream.data(), bs.buffer.data(), bs.size());

	auto end = std::chrono::steady_clock::now();
	auto deltams = std::chrono::duration_cast<std::chrono::milliseconds>(end - start);
	std::cout << "  encoding base time " << deltams.count() << "sec" << std::endl;

	//rec
	EBBasicDecoder decoder;
	 if (!decoder.unserialized(bs)) {
		 std::cout << " Failed DecodeMesh From Buffer" << std::endl;
	 }
	Model* outputModel = new Model();
	decoder.decode(*outputModel);

	Model meshDracoOpt2 = *outputModel; 
	TriMesh<MeshType> tempMesh;
	convertOptimizedBack(meshDracoOpt2, tempMesh); 
	reconMesh = std::move(tempMesh);
	return true;
}


template<typename UintTypeT>
void writeVarUintToStream(std::ofstream& os, UintTypeT u) {
	uint8_t out = u & 0x7F;
	if (u >= 0x80) {
		os.put(static_cast<char>(out | 0x80));
		writeVarUintToStream(os, u >> 7);
		return;
	}
	os.put(static_cast<char>(out));
}

template<typename T>
void writeRaw(std::ofstream& os, const T& u) {
	os.write(reinterpret_cast<const char*>(&u), sizeof(T));
}

uint32_t ConvertSignedIntToSymbol(int32_t val) {
	if (val >= 0) {
		return (val) << 1;
	}
	val = -(val + 1);
	uint32_t ret = (val);
	ret <<= 1;
	ret |= 1;
	return ret;
}

bool mcemEncoder::serialized(const draco::EBBasicEncoder& encoder, Bitstream& bs) {
	const auto& ovTable = encoder.getOvTable();
	const auto& uvCornerTable = encoder.getUvCornerTable();
	const auto& cfg = encoder.getcfg();
	const auto& minPos = encoder.getMinPos();
	const auto& maxPos = encoder.getMaxPos();
	const auto& minCol = encoder.getMinCol();
	const auto& maxCol = encoder.getMaxCol();
	const auto& minNrm = encoder.getMinNrm();
	const auto& maxNrm = encoder.getMaxNrm();
	const auto& minUv = encoder.getMinUv();
	const auto& maxUv = encoder.getMaxUv();
	const auto& numOfVertices = encoder.getNumOfVertices();
	const auto& numOfTriangles = encoder.getNumOfTriangles();
	auto qt = encoder.getQt();
	auto qp = encoder.getQp();
	int qn = encoder.getQn();
	int qc = encoder.getQc();
	int gshift = encoder.getGshift();
	const bool Yuv = encoder.isYuv();

	const auto& N = encoder.getVertexCount();
	const auto& T = encoder.getTriangleCount();
	const auto& M = encoder.getM();
	const auto& MGeo = encoder.getMGeo();
	const auto& MI = encoder.getMI();
	const auto& U = encoder.getU();
	const auto& UF = encoder.getUF();
	const auto& MC = encoder.getMC();

	const auto& ccCount = encoder.getCcCount();
	const auto& CornerVisited = encoder.getCornerVisited();
	const auto& VertexToModeS = encoder.getVertexToModeS();
	const auto& FirstVisitedCorner = encoder.getFirstVisitedCorner();
	const auto& VertexToCorner = encoder.getVertexToCorner();

	const auto& oClers = encoder.getOClers();
	const auto& oHandles = encoder.getOHandles();
	const auto& oHandleSizes = encoder.getOHandleSizes();
	const auto& oVertices = encoder.getOVertices();
	const auto& oUVCoords = encoder.getOUVCoords();
	const auto& sVertices = encoder.getSVertices();
	const auto& sUVCoords = encoder.getSUVCoords();
	const auto& oFids = encoder.getOFids();
	const auto& oNotPredictedFaceId = encoder.getONotPredictedFaceId();
	const auto& oFidsIdIsDifferent = encoder.getOFidsIdIsDifferent();
	const auto& oFaceIdIsRight = encoder.getOFaceIdIsRight();
	const auto& oFaceIdIsLeft = encoder.getOFaceIdIsLeft();
	const auto& oFaceIdIsFacing = encoder.getOFaceIdIsFacing();
	const auto& prevFaceId = encoder.getPrevFaceId();
	const auto& MarkingS = encoder.getMarkingS();
	const auto& OrderS = encoder.getOrderS();
	const auto& OrderBoundary = encoder.getOrderBoundary();

	const auto& oDummies = encoder.getODummies();
	const auto& orientations = encoder.getOrientations();
	const auto& processedCorners = encoder.getProcessedCorners();
	const auto& ccStartCorners = encoder.getCcStartCorners();
	const auto& ccProcessedEndIdx = encoder.getCcProcessedEndIdx();
	const auto& reconstructUV = encoder.getReconstructUV();
	const auto& GeoToUV = encoder.getGeoToUV();
	const auto& UVvertices = encoder.getUVvertices();
	const auto& markCorners = encoder.getMarkCorners();
	const auto& flag = encoder.getFlag();
	const auto& mc = encoder.getMc();
	const auto& countnotC = encoder.getCountnotC();

	const auto& oDuplicateSplitVertexIdx = encoder.getODuplicateSplitVertexIdx();
	const auto& oDuplicatesOnStart = encoder.getODuplicatesOnStart();
	const auto& processedDupIdx = encoder.getProcessedDupIdx();
	const auto& isVertexDup = encoder.getIsVertexDup();
	const auto& posSkipDup = encoder.getPosSkipDup();

	if (ovTable.uvcoords.empty()) // or sUVCoords or oUVCoords empy
		qt = -1; // override user setting if no uv in bitstream - used for decoding

	bs.write('b');
	const bool hasSeparateUvIndex = ovTable.OTC.size();
	const bool hasFID = ovTable.ids.size();

	uint8_t flags = (uint8_t(cfg.intAttr) << 0)
		| (uint8_t(hasSeparateUvIndex) << 1)
		| (uint8_t(cfg.deduplicate) << 2)
		| (uint8_t(hasFID) << 3);
	bs.write(flags);
	bs.write(uint8_t(qp + 1));
	bs.write(uint8_t(qt + 1));
	bs.write(uint8_t(qn + 1));
	bs.write(uint8_t(qc + 1));
	bs.writeVarUint(oVertices.size());
	bs.writeVarUint(oUVCoords.size());

	if (qp >= 7 && !cfg.intAttr) {
		bs.writeRaw(minPos.x);
		bs.writeRaw(minPos.y);
		bs.writeRaw(minPos.z);
		bs.writeRaw(maxPos.x);
		bs.writeRaw(maxPos.y);
		bs.writeRaw(maxPos.z);
	}
	if (qt >= 7 && !ovTable.uvcoords.empty() && !cfg.intAttr) {
		bs.writeRaw(minUv.x);
		bs.writeRaw(minUv.y);
		bs.writeRaw(maxUv.x);
		bs.writeRaw(maxUv.y);
	}
	//
	bs.writeVarUint(numOfTriangles);
	bs.writeVarUint(oClers.size());
	bs.writeVarUint(ccCount);
	bs.writeVarUint(oHandleSizes.size());
	bs.writeVarUint(oDummies.size());
	init_aec_context_tab();
	// Payload
	if (hasFID)
	{
		bs.writeVarUint(oNotPredictedFaceId.size());
		bs.writeVarUint(oFidsIdIsDifferent.size());
		bs.writeVarUint(oFaceIdIsRight.size());
		bs.writeVarUint(oFaceIdIsLeft.size());
		bs.writeVarUint(oFaceIdIsFacing.size());

		TEncBacTop ac, acR, acL, acF, acD;
		TComBufferChunk m_acbufferChunk, m_acRbufferChunk, m_acLbufferChunk, m_acFbufferChunk, m_acDbufferChunk;
		
		//init_aec_context_tab();
		ac.setBufferSize(oNotPredictedFaceId.size() * 4 + 1024);
		acR.setBufferSize(oFaceIdIsRight.size() + 1024);
		acL.setBufferSize(oFaceIdIsLeft.size() + 1024);
		acF.setBufferSize(oFaceIdIsFacing.size() + 1024);
		acD.setBufferSize(oFidsIdIsDifferent.size() + 1024);

		ac.setBitstreamBuffer(m_acbufferChunk);
		acR.setBitstreamBuffer(m_acRbufferChunk);
		acL.setBitstreamBuffer(m_acLbufferChunk);
		acF.setBitstreamBuffer(m_acFbufferChunk);
		acD.setBitstreamBuffer(m_acDbufferChunk);

		ac.initBac();
		for (auto fidRes : oNotPredictedFaceId) {
			ac.encodeExpGolombEntropy(fidRes, 2, 0);
		}

		acR.initBac();
		for (auto fidR : oFaceIdIsRight) {
			acR.encodeEntropysign(fidR,0);
		}

		acL.initBac();
		for (auto fidL : oFaceIdIsLeft) {
			acL.encodeEntropyeq0(fidL,0);
		}

		acF.initBac();
		for (auto fidF : oFaceIdIsFacing) {
			acF.encodeEntropyis(fidF, 0);
		}

		acD.initBac();
		for (auto fidD : oFidsIdIsDifferent) {
			acD.encodeEntropybit1(fidD, 0);
		}

		ac.encodeTerminationFlag();
		ac.encodeFinish();
		auto byteCount = uint32_t(ac.getBitStreamLength());
		bs.writeVarUint(byteCount);
		m_acbufferChunk.writeToBitstream(bs, ac.getBitStreamLength());
		m_acbufferChunk.reset();
		ac.reset();

		acR.encodeTerminationFlag();
		acR.encodeFinish();
		auto RbyteCount = uint32_t(acR.getBitStreamLength());
		bs.writeVarUint(RbyteCount);
		m_acRbufferChunk.writeToBitstream(bs, acR.getBitStreamLength());
		m_acRbufferChunk.reset();
		acR.reset();

		acL.encodeTerminationFlag();
		acL.encodeFinish();
		auto LbyteCount = uint32_t(acL.getBitStreamLength());
		bs.writeVarUint(LbyteCount);
		m_acLbufferChunk.writeToBitstream(bs, acL.getBitStreamLength());
		m_acLbufferChunk.reset();
		acL.reset();

		acF.encodeTerminationFlag();
		acF.encodeFinish();
		auto FbyteCount = uint32_t(acF.getBitStreamLength());
		bs.writeVarUint(FbyteCount);
		m_acFbufferChunk.writeToBitstream(bs, acF.getBitStreamLength());
		m_acFbufferChunk.reset();
		acF.reset();

		acD.encodeTerminationFlag();
		acD.encodeFinish();
		auto DbyteCount = uint32_t(acD.getBitStreamLength());
		bs.writeVarUint(DbyteCount);
		m_acDbufferChunk.writeToBitstream(bs, acD.getBitStreamLength());
		m_acDbufferChunk.reset();
		acD.reset();

		auto totalLength = byteCount + RbyteCount + LbyteCount + FbyteCount + DbyteCount;
		std::cout << "  FaceId bytes = " << totalLength << " bpf = " << 8.0 * (float)(totalLength) / oFidsIdIsDifferent.size() << std::endl;
	}
	// absolute start positions
	{
		bs.writeVarUint(sVertices.size());
		if (sVertices.size())
		{
			const auto aposStart = bs.buffer.size();
			// CAUTION requires qp to be correctly set
			std::vector<uint8_t> tempBS;
			BitstreamRef test(tempBS);
			for (auto i = 0; i < sVertices.size(); ++i)
				for (auto k = 0; k < 3; ++k)
					test.write((long long)sVertices[i][k], qp);

			while (!test.byteAligned()) test.write(0, 1);
			const auto aposLength = test.getPosition().bytes_;

			const auto offset = bs.size();
			bs.resize(offset + aposLength);
			std::copy(test.buffer(), test.buffer() + aposLength, bs.buffer.begin() + offset);
			std::cout << "  Absolute Positions bytes = " << aposLength << ", bpv = " << 8.0 * (float)aposLength / sVertices.size() << std::endl;
		}
	}
	// absolute start uv coords
	if (qt >= 0)
	{
		if (hasSeparateUvIndex)
			bs.writeVarUint(sUVCoords.size());
		if (sUVCoords.size())
		{
			const auto auvStart = bs.buffer.size();
			// CAUTION requires qt to be correctly set
			std::vector<uint8_t> tempBS;
			BitstreamRef test(tempBS); // TODO replace with extended bitstream reader/writer
			for (auto i = 0; i < sUVCoords.size(); ++i)
				for (auto k = 0; k < 2; ++k) {
					test.write((int)sUVCoords[i][k], qt);
				}
			while (!test.byteAligned()) test.write(0, 1);
			const auto auvLength = test.getPosition().bytes_;

			const auto offset = bs.size();
			bs.resize(offset + auvLength);
			std::copy(test.buffer(), test.buffer() + auvLength, bs.buffer.begin() + offset);
			std::cout << "  Absolute UVCoords bytes = " << auvLength << ", bpv = " << 8.0 * (float)auvLength / sUVCoords.size() << std::endl;
		}
	}

	size_t posLength = 0;
	{
		const auto bias = 3;
		const auto bctx = 2;
		bool islow = true;
		TEncBacTop ac;
		TComBufferChunk m_acbufferChunk;
		init_aec_context_tab();
		ac.setBufferSize(oVertices.size() * 3 * 4 + 1024);
		ac.setBitstreamBuffer(m_acbufferChunk);
		ac.initBac();
		for (int32_t k = 0; k < 3; ++k) {
			for (auto i = 0; i < oVertices.size(); ++i) {
				const long long value = (long long)(oVertices[i][k]);
				long long pval;
				const bool isz = (value == 0);

				ac.encodeEntropyeq0(isz, k);
				if (isz) {
					islow = true;continue;
				}

				ac.encodeEntropysign(value < 0, k);
				pval = abs(value) - 1;

				for (int k = 0; k < bias; ++k) {
					const auto ctx = min(k, bctx - 1);

					if (pval <= k) {
						ac.encodeEntropyxy(0, islow, ctx);
						break;
					}
					ac.encodeEntropyxy(1, islow, ctx);

				}

				islow = pval < bias;
				if (pval >= bias) {
					int egVal = pval - bias;
					ac.encodeExpGolombEntropy(egVal, gshift, k);
				}
			}
		}

		ac.encodeTerminationFlag();
		ac.encodeFinish();
		auto posLength = uint32_t(ac.getBitStreamLength());
		bs.writeVarUint(posLength);
		bs.write((uint8_t)gshift);;
		m_acbufferChunk.writeToBitstream(bs, ac.getBitStreamLength());
		m_acbufferChunk.reset();
		ac.reset();
		std::cout << "  Positions bytes = " << posLength << ", bpv = " << 8.0 * (float)posLength / oVertices.size() << std::endl;
	}

	size_t uvLength = 0;
	if (qt >= 0)
	{
		{
			const auto bias = 3;
			const auto bctx = 2;
			bool islow = true;
			TEncBacTop ac;
			TComBufferChunk m_acbufferChunk;
			init_aec_context_tab();
			ac.setBufferSize(oUVCoords.size() * 3 * 4 + 1024);
			ac.setBitstreamBuffer(m_acbufferChunk);
			ac.initBac();
			for (auto i = 0; i < oUVCoords.size(); ++i) {
				for (int32_t k = 0; k < 2; ++k) {
					const int value = (int)(oUVCoords[i][k]);
					int pval;
					const bool isz = (value == 0);
					ac.encodeEntropyeq0(isz, k); 
					if (isz) {
						islow = true;continue;
					}
					ac.encodeEntropysign(value < 0, k);
					pval = abs(value) - 1;
					for (int k = 0; k < bias; ++k) {
						auto ctx = min(k, bctx - 1);
						if (pval <= k) {
							ac.encodeEntropyxy(0, islow, ctx);
							break;
						}
						ac.encodeEntropyxy(1, islow, ctx);
					}

					islow = pval < bias;
					if (pval >= bias) {
						int egVal = pval - bias;
						ac.encodeExpGolombEntropy(egVal, gshift, k);
					}
				}
			}

			ac.encodeTerminationFlag();
			ac.encodeFinish();
			auto posLength = uint32_t(ac.getBitStreamLength());
			bs.writeVarUint(posLength);
			bs.write((uint8_t)gshift);
			m_acbufferChunk.writeToBitstream(bs, ac.getBitStreamLength());
			m_acbufferChunk.reset();
			ac.reset();
		}

		std::cout << "  UVCoods bytes = " << uvLength << ", bpv = " << 8.0 * (float)uvLength / oUVCoords.size() << std::endl;
	}
	
	// extra data for mpara 
	if (cfg.uvPred == EBConfig::UvPred::STRETCH)
	{
		bs.writeVarUint(orientations.size());
		size_t uvOrientationLength = 0;
		if (orientations.size()) {
			TEncBacTop ac;
			TComBufferChunk m_acbufferChunk;
			init_aec_context_tab();
			ac.setBufferSize(orientations.size() + 1024);
			ac.setBitstreamBuffer(m_acbufferChunk);
			ac.initBac();
			for (auto it = orientations.begin(); it != orientations.end(); ++it) {
				int32_t delta = *it;
				ac.encodeEntropysign(delta,0);
			}
			ac.encodeTerminationFlag();
			ac.encodeFinish();
			uvOrientationLength = uint32_t(ac.getBitStreamLength());
			const auto byteCount = uint32_t(uvOrientationLength);
			bs.writeVarUint(byteCount);
			m_acbufferChunk.writeToBitstream(bs, ac.getBitStreamLength());
			m_acbufferChunk.reset();
			ac.reset();
			std::cout << "  UVCoords auxiliary orientation selection bytes = " << uvOrientationLength << " bpv = " << 8.0 * (float)uvOrientationLength / orientations.size() << std::endl;
		}
	}

	// extra data for uv coord when separte uv indices - should be replicated for all non geo attributes
	if (hasSeparateUvIndex)
	{
		bs.writeVarUint(UVvertices.size());

		const auto bias = 3;
		TEncBacTop ac;
		TComBufferChunk m_acbufferChunk;
		init_aec_context_tab();
		ac.setBufferSize(UVvertices.size() + 1024);
		ac.setBitstreamBuffer(m_acbufferChunk);
		ac.initBac();
		bool islow = true;
		for (auto i = 0; i < UVvertices.size(); ++i) {
			const int value = UVvertices[i];
			int pval;
			const bool isz = (value == 0);
			ac.encodeEntropyeq0(isz,0);
			if (isz) {
				islow = true; continue;
			}
			pval = value - 1;
			for (int k = 0; k < bias; ++k)
			{
				if (pval <= k) {
					ac.encodeEntropyxy(0, islow,k);
					break;
				}
				ac.encodeEntropyxy(1, islow,k);
			}
			islow = pval < bias;
			if (pval >= bias) {
				auto ev = pval - bias;
				ac.encodeExpGolombEntropy(ev, gshift, 0);
			}
		}
		ac.encodeTerminationFlag();
		ac.encodeFinish();
		auto UVverticesLength = uint32_t(ac.getBitStreamLength());
		const auto byteCount = uint32_t(UVverticesLength);
		bs.writeVarUint(byteCount);
		bs.write((uint8_t)gshift);
		m_acbufferChunk.writeToBitstream(bs, ac.getBitStreamLength());
		m_acbufferChunk.reset();
		ac.reset();
		std::cout << "  UVvertices auxiliary seam bytes = " << UVverticesLength << ", bpv = " << 8.0 * (float)UVverticesLength / oUVCoords.size() << std::endl;
	}
	else
	{
		std::cout << "  no UVvertices " << std::endl;
	}

	// CLERS 
	std::map<char, uint32_t> clersToInt = { {'C',0}, {'S',1}, {'L',3}, {'R',5},{'E',7} };    // per state code to truncted unary coded value 
	std::vector<uint32_t> clersUI32;
	clersUI32.reserve(oClers.size());
	for (auto i = 0; i < oClers.size(); ++i) {
		const auto symb = clersToInt.find(oClers[i])->second;
		clersUI32.push_back(symb);
	}
	size_t topoLength = 0;
	{
		// alternative using binary coding for clers symbols and three bit contexts
		// adding context selection based on previous symbol
		int prev = 0;
		int prevprev = 0;
		int Crun = 0;
		TEncBacTop ac;
		TComBufferChunk m_acbufferChunk;
		init_aec_context_tab();
		ac.setBufferSize(oClers.size() + 1024);
		ac.setBitstreamBuffer(m_acbufferChunk);
		ac.initBac();
		int pS = 0; //'C'
		bool useExtended = (clersUI32.size() > 3000); // fixed threshold is this basic variant
		for (auto i = 0; i < clersUI32.size(); ++i) {
			const auto value = clersUI32[i];
			const bool isNotC = (value & 1);
			ac.encodeEntropyis(isNotC, pS);
			if (isNotC)
			{
				const bool bit1 = (value & 2);
				const bool bit2 = (value & 4);
				ac.encodeEntropybit1(bit1, pS);
				if (bit1)
					ac.encodeEntropybit12(bit2, pS);
				else
					ac.encodeEntropybit02(bit2, pS);
			}

			prevprev = prev;
			prev = (value + 1) >> 1; // C:0->0, S:1->1, L:3->2, R:5->3, E:7->4

			Crun = isNotC ? 0 : Crun + 1;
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
		}
		ac.encodeTerminationFlag();
		ac.encodeFinish();
		topoLength = uint32_t(ac.getBitStreamLength());
		bs.writeVarUint(topoLength);
		m_acbufferChunk.writeToBitstream(bs, ac.getBitStreamLength());
		m_acbufferChunk.reset();
		ac.reset();

	}
	std::cout << "  Topology bytes = " << topoLength << ", bpf = " << 8.0 * (float)topoLength / oClers.size() << std::endl;

	if (MarkingS.size() != 0) {
		bs.writeVarUint(MarkingS.size());
		context_t ctxCoeffRemPrefix[12];
		context_t ctxCoeffRemSuffix[12];
		const auto bias = 3;
		context_t ctxz;

		TEncBacTop ac;
		TComBufferChunk m_acbufferChunk;
		init_aec_context_tab();
		ac.setBufferSize(MarkingS.size() + 1024);
		ac.setBitstreamBuffer(m_acbufferChunk);
		ac.initBac();

		bool islow = true;
		for (auto i = 0; i < MarkingS.size(); ++i) {
			const int value = MarkingS[i];
			int pval;
			const bool isz = (value == 0);
			ac.encodeEntropysign(isz, 0);
			if (isz) {
				islow = true; continue;
			}
			pval = value - 1;
			for (int k = 0; k < bias; ++k)
			{
				if (pval <= k) {
					ac.encodeEntropyxy(0, islow, k);
					break;
				}
				ac.encodeEntropyxy(1, islow, k);
			}
			islow = pval < bias;
			if (pval >= bias) {
				int egVal = pval - bias;
				ac.encodeExpGolombEntropy(egVal, gshift, 0);
			}
		}
		ac.encodeTerminationFlag();
		ac.encodeFinish();
		auto MSLength = uint32_t(ac.getBitStreamLength());
		bs.writeVarUint(MSLength);
		bs.writeVarUint((uint8_t)gshift);
		m_acbufferChunk.writeToBitstream(bs, ac.getBitStreamLength());
		m_acbufferChunk.reset();
		ac.reset();
	}

	bs.writeVarUint(OrderS.size());
	if (OrderS.size()) {
		for (auto i = 0; i < OrderS.size(); ++i) {
			int value = (i > 0) ? OrderS[i] - OrderS[i - 1] : OrderS[0];
			bs.writeVarUint(ConvertSignedIntToSymbol(value));
		}
	}
	bs.writeVarUint(OrderBoundary.size());
	if (OrderBoundary.size()) {
		for (auto i = 0; i < OrderBoundary.size(); ++i) {
			int value = (i > 0) ? OrderBoundary[i] - OrderBoundary[i - 1] : OrderBoundary[0];
			bs.writeVarUint(ConvertSignedIntToSymbol(value));
		}
	}

	{ // handles
		size_t handleOrientationLength = 0;
		if (oHandles.size()) {
			for (auto i = 0; i < oHandleSizes.size() / 2; ++i) {
				bs.writeVarUint(oHandleSizes[2 * i + 0] - (i ? oHandleSizes[2 * i - 2] : 0)); // cc offset
				bs.writeVarUint(oHandleSizes[2 * i + 1] - (i ? oHandleSizes[2 * i - 1] : 0)); // handle index offset
			}

			int prev1 = 0;
			int prev2 = 0;
			const auto nexp = 8;
			const auto capexp = 3;
			context_t   ctx1, ctx2, cexp[nexp];
			context_t sctx;
			TEncBacTop ac;
			TComBufferChunk m_acbufferChunk;
			init_aec_context_tab();
			ac.setBufferSize(oHandles.size() * 32 + 1024);
			ac.setBitstreamBuffer(m_acbufferChunk);
			ac.initBac();
			int fixed = 0;
			for (auto i = 0; i < oHandles.size() / 2; i++) {
				int cur1 = (abs(oHandles[2 * i + 0]) - 2) / 3;
				// no need to encode the sign in forward mode, it is allways positive
				//ac.encode(oHandles[2 * i + 0] > 0, ctx1);       // AC encode the sign of h1, using ctx1
				int cur2 = (oHandles[2 * i + 1] - 1) / 3;

				const int h2shift = (oHandles[2 * i + 1] - 1) % 3;
				ac.encodeEntropyis(h2shift == 0 ? 0 : 1, 0);      
				if (h2shift != 0) {
					ac.encodeEntropyis(h2shift == 2 ? 1 : 0, 0);  
				}

				int delta1 = cur1 - prev1;
				unsigned int val1 = 2 * abs(delta1) - (delta1 < 0 ? 1 : 0);
				int nb1 = max(1, (int)std::ceil(std::log2(val1 + 1) / 4));

				for (int j = 1; j < nb1; ++j) {
					ac.encodeEntropysign(1, 0);
				}
				ac.encodeEntropysign(0, 0);

				for (int j = 4 * nb1 - 1; j >= 0; --j) {
					ac.encodeEntropysign((val1 >> j) & 1, 0);
				}

				int delta2 = cur2 - prev2;
				unsigned int val2 = 2 * abs(delta2) - (delta2 < 0 ? 1 : 0);
				int nb2 = max(1, (int)std::ceil(std::log2(val2 + 1) / 4));

				for (int j = 1; j < nb2; ++j) {
					ac.encodeEntropyis(1, 0);
				}
				ac.encodeEntropyis(0, 0);

				for (int j = 4 * nb2 - 1; j >= 0; --j) {
					ac.encodeEntropyis((val2 >> j) & 1, 0);
				}
				prev1 = cur1;
				prev2 = cur2;
			}

			ac.encodeTerminationFlag();
			ac.encodeFinish();
			auto handleLength = uint32_t(ac.getBitStreamLength());
			bs.writeVarUint(handleLength);
			m_acbufferChunk.writeToBitstream(bs, ac.getBitStreamLength());
			m_acbufferChunk.reset();
			ac.reset();
		}

	}
	for (auto i = 0; i < oDummies.size(); ++i) {
		const auto value = (i > 0) ? oDummies[i] - oDummies[i - 1] : oDummies[0];
		bs.writeVarUint(value);
	}

	if (cfg.deduplicate)
	{
		bs.writeVarUint(oDuplicateSplitVertexIdx.size());
		if (oDuplicateSplitVertexIdx.size())
		{
			for (auto i = 0; i < oDuplicateSplitVertexIdx.size(); ++i)
				bs.writeVarUint(oDuplicateSplitVertexIdx[i]);

			context_t ctx;
			TEncBacTop ac;
			TComBufferChunk m_acbufferChunk;
			init_aec_context_tab();
			ac.setBufferSize(isVertexDup.size() + 10);
			ac.setBitstreamBuffer(m_acbufferChunk);
			ac.initBac();
			for (auto i = 0; i < isVertexDup.size(); ++i) {
				ac.encodeEntropy(isVertexDup[i], &ctx);
			}
			ac.encodeTerminationFlag();
			ac.encodeFinish();
			auto handleLength = uint32_t(ac.getBitStreamLength());
			bs.writeVarUint(handleLength);
			m_acbufferChunk.writeToBitstream(bs, ac.getBitStreamLength());
			m_acbufferChunk.reset();
			ac.reset();

			std::cout << "  binary signallisation of duplicate indices = " << handleLength << std::endl;

		}
	}
	return true;
}
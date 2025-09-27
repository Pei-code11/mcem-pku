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
*    nor the names of its contributors maybe used to endorse or promote products
*    derived from this software without
*    specific prior written permission.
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
#include "draco/core/bit_utils.h"
#include "comBacCore.h"
#include "draco/compression/mesh/mesh_edgebreaker_decoder_impl.h"
#include "draco/mesh/mesh.h"
#include <iomanip> 
//#include "decBacCore.h"

using namespace draco;
///< \in TLibCommon

/**
 * Implementation of TComBitstream
 * bitstream buffer operations
 */

//////////////////////////////////////////////////////////////////////////
// Public class functions
//////////////////////////////////////////////////////////////////////////

TComBitstream::TComBitstream() {
  init();
}

TComBitstream::~TComBitstream() {
  reset();
}

void TComBitstream::reset() {
  if (addr)
    free((unsigned char*)addr);
  if (addr2)
    free((unsigned char*)addr2);
  init();
}

void TComBitstream::allocateBuffSize(const size_t buffSize) {
  ///< allocate bitstream buffer
  if (addr == nullptr) {
    addr = (unsigned char*)calloc(1, buffSize);
    assert(checkCond(addr != NULL, "Error: cannot allocate bitstream buffer!"));
  }
  if (addr2 == nullptr) {
    addr2 = (unsigned char*)calloc(1, buffSize);
    assert(checkCond(addr2 != NULL, "Error: cannot allocate bitstream buffer!"));
  }
  ssize = (int)buffSize;
  bsize = (int)buffSize;
  err = 0;
}

void* TComBitstream::getBitStreamBuffer() {
  return addr;
}

void TComBufferChunk::writeDataToBitstream(ofstream* outBitstream, uint64_t length) {
	outBitstream->write((char*)getBitStreamBuffer(), length);
}

void TComBufferChunk::writeToBitstream(Bitstream& outBitstream, uint64_t length) {
	uint8_t* src = static_cast<uint8_t*>(this->getBitStreamBuffer());

	if (length > static_cast<uint64_t>(this->ssize)) {
		throw std::out_of_range("Requested length exceeds buffer size");
	}

	outBitstream.vector().insert(
		outBitstream.vector().end(),
		src,
		src + length
	);
}


bool TComBufferChunk::readFromBitstream(std::vector<char>& inBuffer) {
    size_t buffersize = (1 << 28);
    allocateBuffSize(buffersize);
    char* pucBuffer = (char*)getBitStreamBuffer();
    if (pucBuffer != nullptr) {
        std::memcpy(pucBuffer, inBuffer.data(), inBuffer.size());
        buffersize = initParsingConvertPayloadToRBSP(inBuffer.size(), (unsigned char*)addr, (unsigned char*)addr2);;
        allocateBuffSize(buffersize);
        return true;
    }
    else {
        return false;
    }
}

void TComBufferChunk::writeFinalCodeToBitstream(ofstream* outBitstream) {
	outBitstream->put(0);
	outBitstream->put(0);
	outBitstream->put(1);
	outBitstream->put(sequence_end_code);
}

void TComBufferChunk::writeStartCodeToBitstream(ofstream* outBitstream) {
	switch (getBufferType()) {
		case BufferChunkType(BCT_SPS):
			outBitstream->put(sequence_start_code);
			break;
		case BufferChunkType(BCT_MESH):
			outBitstream->put(mesh_payload_start_code);
			break;
		case BufferChunkType(BCT_GEOM):
			outBitstream->put(geometry_payload_start_code);
			break;
		case BufferChunkType(BCT_TEXTURE):
			outBitstream->put(texture_payload_start_code);
			break;
		default:
			break;
	}
}

void TComBufferChunk::writeToBitstream(ofstream* outBitstream, uint64_t length) {
	///< write start code
	outBitstream->put(0);
	outBitstream->put(0);
	outBitstream->put(1);

	///< write buffer start code
	writeStartCodeToBitstream(outBitstream);

	///< write buffer chunk data
	outBitstream->write((char*)getBitStreamBuffer(), length);
}

BufferChunkType TComBufferChunk::determineBufferType(const uint32_t& startCode) {
	switch (startCode) {
	case sequence_start_code:
		return BufferChunkType(BCT_SPS);
		break;
	case mesh_payload_start_code:
		return BufferChunkType(BCT_MESH);
		break;
	case geometry_payload_start_code:
		return BufferChunkType(BCT_GEOM);
		break;
	case texture_payload_start_code:
		return BufferChunkType(BCT_TEXTURE);
		break;
	case sequence_end_code:
		return BufferChunkType(BCT_MAX);
		break;
	default:
		return BufferChunkType(BCT_MIN);
		break;
	}
	return BufferChunkType(BCT_MIN);
}

int TComBufferChunk::readFromBitstream(ifstream& inBitstream, int buffersize, bool& decodeSequence, uint8_t& nextStartCode) {
	///< read start code 00 00 01
	if (!checkCond(inBitstream.get() == 0x00, "Error: invalid start code!"))
		return EXIT_FAILURE;
	if (!checkCond(inBitstream.get() == 0x00, "Error: invalid start code!"))
		return EXIT_FAILURE;
	if (!checkCond(inBitstream.get() == 0x01, "Error: invalid start code!"))
		return EXIT_FAILURE;

	uint8_t startCode = inBitstream.get();

	m_bufferType = determineBufferType(startCode);
	nextStartCode = 0;
	if (startCode == sequence_end_code) {
		decodeSequence = true;
		return EXIT_SUCCESS;
	}


	if (m_bufferType == BCT_SPS)
		allocateBuffSize(MAX_HEADER_BS_BUF);
	else
		allocateBuffSize(buffersize);

	size_t length = 0;
	if (readBufferChunk(inBitstream, length, nextStartCode) ==
		EXIT_FAILURE)  ///< read buffer chunk data
		return EXIT_FAILURE;

	if (m_bufferType == BCT_TEXTURE|| m_bufferType == BCT_MESH) {
		unsigned char* pucRead = (unsigned char*)addr;
		unsigned char* pucWrite = (unsigned char*)addr2;
		size_t writeOffset = 0;
		unsigned int zeroCountLocal = 0;

		for (size_t i = 0; i < length; ++i) {
			unsigned char cur = pucRead[i];
			if (zeroCountLocal >= 2 && cur == 0x02) {
				zeroCountLocal = 0;
				continue;
			}
			pucWrite[writeOffset++] = cur;
			if (cur == 0x00) {
				++zeroCountLocal;
			}
			else {
				zeroCountLocal = 0;
			}
		}
		memcpy(addr, pucWrite, writeOffset);
		this->ssize = (int)writeOffset;
		return EXIT_SUCCESS;
	}

	length = initParsingConvertPayloadToRBSP(length, (unsigned char*)addr, (unsigned char*)addr2);  ///< demulate
	allocateBuffSize(length);
	return EXIT_SUCCESS;
}


TComBufferChunk::TComBufferChunk(BufferChunkType bufferType) {
	m_bufferType = bufferType;
}

void TComBufferChunk::setBufferType(BufferChunkType bufferType) {
	m_bufferType = bufferType;
}

BufferChunkType TComBufferChunk::getBufferType() {
	return m_bufferType;
}

int TComBufferChunk::readBufferChunk(ifstream& inBitstream, size_t& bufferChunkSize,
	uint8_t& nextStartCode) {
	unsigned char* pucBuffer = (unsigned char*)getBitStreamBuffer();
	unsigned char ucByte = 0;
	char bEndOfStream = 0;

	int iNextStartCodeBytes = 0;
	unsigned int iBytesRead = 0;
	unsigned int uiZeros = 0;
	unsigned char pucBuffer_Temp[16];
	int iBytesRead_Temp = 0;

	while (true) {
		inBitstream.read((char*)&ucByte, 1);

		if (inBitstream.eof()) {
			iNextStartCodeBytes = 0;
			bEndOfStream = 1;
			break;
		}
		pucBuffer[iBytesRead++] = ucByte;
		if (ucByte > 1)  ///< ucByte != 0 && UChar != 1
			uiZeros = 0;
		else if (ucByte == 0)  ///< 00
			uiZeros++;
		else if (uiZeros > 1)  ///< 00 00
		{
			iBytesRead_Temp = 0;
			pucBuffer_Temp[iBytesRead_Temp] = ucByte;

			iBytesRead_Temp++;
			inBitstream.read((char*)&ucByte, 1);

			pucBuffer_Temp[iBytesRead_Temp] = ucByte;
			pucBuffer[iBytesRead++] = ucByte;
			iBytesRead_Temp++;

			if (pucBuffer_Temp[0] == 0x01 &&
				(pucBuffer_Temp[1] >= start_code_lower &&
					pucBuffer_Temp[1] <= start_code_upper))  ///< 00 00 01 CODE
			{
				iNextStartCodeBytes = 2 + 1 + 1;  ///< encounter the next start code
				nextStartCode = pucBuffer_Temp[1];
				uiZeros = 0;
				break;
			}
			else {
				uiZeros = 0;
				iNextStartCodeBytes = 0;
			}
		}
		else {
			uiZeros = 0;
		}
	}
	bufferChunkSize = iBytesRead - iNextStartCodeBytes;

	if (bEndOfStream)
		return EXIT_SUCCESS;

	inBitstream.seekg(-1 * iNextStartCodeBytes,
		std::ios_base::cur);  ///< go back four bytes of start code
	return EXIT_SUCCESS;
}

size_t TComBufferChunk::initParsingConvertPayloadToRBSP(const size_t uiBytesRead, unsigned char* pBuffer,
	unsigned char* pBuffer2) {
	unsigned int uiZeroCount = 0;
	unsigned int uiBytesReadOffset = 0;
	unsigned int uiBitsReadOffset = 0;
	const unsigned char* pucRead = pBuffer;
	unsigned char* pucWrite = pBuffer2;
	unsigned int uiWriteOffset = uiBytesReadOffset;
	unsigned char ucCurByte = pucRead[uiBytesReadOffset];

	for (uiBytesReadOffset = 0; uiBytesReadOffset < uiBytesRead; uiBytesReadOffset++) {
		ucCurByte = pucRead[uiBytesReadOffset];
		if (2 <= uiZeroCount && 0x02 == pucRead[uiBytesReadOffset]) {
			pucWrite[uiWriteOffset] = ((pucRead[uiBytesReadOffset] >> 2) << (uiBitsReadOffset + 2));
			uiBitsReadOffset += 2;
			uiZeroCount = 0;
			if (uiBitsReadOffset >= 8) {
				uiBitsReadOffset = 0;
				continue;
			}
			if (uiBytesReadOffset >= uiBytesRead) {
				break;
			}
		}
		else if (2 <= uiZeroCount && 0x01 == pucRead[uiBytesReadOffset]) {
			uiBitsReadOffset = 0;
			pucWrite[uiWriteOffset] = pucRead[uiBytesReadOffset];
		}
		else {
			pucWrite[uiWriteOffset] = (pucRead[uiBytesReadOffset] << uiBitsReadOffset);
		}

		if (uiBytesReadOffset + 1 < uiBytesRead) {
			pucWrite[uiWriteOffset] |= (pucRead[uiBytesReadOffset + 1] >> (8 - uiBitsReadOffset));
		}
		uiWriteOffset++;

		if (0x00 == ucCurByte) {
			uiZeroCount++;
		}
		else {
			uiZeroCount = 0;
		}
	}

	// th just clear the remaining bits in the buffer
	for (unsigned int ui = uiWriteOffset; ui < uiBytesRead; ui++) {
		pucWrite[ui] = 0;
	}
	memcpy(pBuffer, pBuffer2, uiWriteOffset);
	return uiBytesRead;
}
//////////////////////////////////////////////////////////////////////////
// Private class functions
//////////////////////////////////////////////////////////////////////////

void TComBitstream::init() {
  addr = addr2 = pddr = nullptr;
  bsize = ssize = err = 0;
  memset(ndata, 0, 4 * sizeof(int));
  memset(pdata, 0, 4 * sizeof(void*));
  memset(ts, 0, sizeof(long long));
}

///< \}

bool EBBasicDecoder::decode(Model& output) {

    std::cout << "  Basic Edgebreaker method selected" << std::endl;

    initDecompression();
    startDecompression();

    if (!cfg.intAttr)
        dequantize();
    //postReindex();
    postProcess(output);

    return true;
}
//bool EBBasicDecoder::load(const CTMesh& ovTable) {
//    _ovTable = ovTable;
//}

bool EBDecoderBase::dequantize(void) {

    // quantize position
    auto& positions = _ovTable.positions;
    if (!positions.empty() && qp >= 7) {

        const int32_t   maxPositionQuantizedValue = (1u << static_cast<uint32_t>(qp)) - 1;
        const Vec3 diag = maxPos - minPos;
        const float     range = max(max(diag.x, diag.y), diag.z);
        const float     scale = range / maxPositionQuantizedValue;

        for (size_t i = 0; i < positions.size(); i++) {
            positions[i] = positions[i] * scale + minPos;
        }
    }

    // quantize UV coordinates
    auto& uvcoords = _ovTable.uvcoords;
    if (!uvcoords.empty() && qt >= 7) {

        const int32_t   maxUVcoordQuantizedValue = (1u << static_cast<uint32_t>(qt)) - 1;
        const Vec2 diag = maxUv - minUv;
        const float     range = max(diag.x, diag.y);
        float           scale = range / maxUVcoordQuantizedValue;

        for (size_t i = 0; i < uvcoords.size(); i++) {
            uvcoords[i] = uvcoords[i] * scale + minUv;
        }
    }

    // quantize normals
    auto& normals = _ovTable.normals;
    if (!normals.empty() && qn >= 7) {

        const int32_t   maxNormalQuantizedValue = (1u << static_cast<uint32_t>(qn)) - 1;
        const Vec3 diag = maxNrm - minNrm;
        const float     range = max(max(diag.x, diag.y), diag.z);
        const float     scale = range / maxNormalQuantizedValue;

        for (size_t i = 0; i < normals.size(); i++) {
            normals[i] = normals[i] * scale + minNrm;
        }
    }

    // quantize colors
    // TODO

    return true;
}


//
void EBBasicDecoder::initDecompression()
{

    auto& G = _ovTable.positions;
    auto& O = _ovTable.O;
    auto& V = _ovTable.V;
    auto& TC = _ovTable.TC;
    auto& OTC = _ovTable.OTC;
    if (sVertices.size()) // mpara case with separate table
        numOfVertices = iVertices.size() + sVertices.size() + iDummyVertices.size() + numAddedDupVert;
    else
        numOfVertices = iVertices.size() + numAddedDupVert;

    // Allocate & Init Memory for Tables
    V.resize(3 * numOfTriangles, -1);		// table of vertex Ids for each corner
    O.resize(3 * numOfTriangles, -3);		// table of opposite corner Ids for each corner or free edge orientation
    TC.resize(3 * numOfTriangles, -1);
    OTC.resize(3 * numOfTriangles, -3);
    VertexToModeS_.resize(numOfVertices);
    VertexToCorner_.resize(numOfVertices);
    GeoToUV_.resize(numOfTriangles * 3);

    if (hasSeparateUvIndex)
        numOfUVCoords = iUVCoords.size() + sUVCoords.size();
    else
        numOfUVCoords = numOfVertices;

    // Allocate & Init memory for M and U tables
    _D.resize(numOfVertices, 0);
    _M.resize(numOfVertices, 0);
    _U.resize(numOfTriangles, 0);
    if (hasSeparateUvIndex)
        _MC.resize(numOfUVCoords, 0);

    // Init D table 
    for (const auto& d : iDummyVertices)
    {
        _D[d] = 1;
    }
    // Allocate memory for geometry array
    G.resize(numOfVertices);

    if (iUVCoords.size() != 0)
        _ovTable.uvcoords.resize(numOfUVCoords);

    if (iNotPredictedFaceId.size() != 0)
    {
        UF.resize(numOfTriangles, 0); // should be bool or redundant with _ovTable.ids if -1 never used as an id
        _ovTable.ids.resize(numOfTriangles, -1);
        prevFid = -1;
    }
}

//
void EBBasicDecoder::startDecompression()
{

    // init some global variables
    startCorner = 0;
    startSymbol = 0;
    startHandle = 0;
    startTriangle = 0;
    startVertex = 0;
    startUVCoord = 0;
    ccCount = 0;
    Vcur = 0;
    Dcur = 0;

    do {
        ccStartCorners.push_back(startCorner);
        // shortcuts
        auto G = &(_ovTable.positions.data()[startVertex]);
        auto O = &(_ovTable.O.data()[startCorner]);
        auto OTC = &(_ovTable.OTC.data()[startCorner]);
        auto V = &(_ovTable.V.data()[startCorner]);
        auto TC = &(_ovTable.TC.data()[startCorner]);
        auto U = &(_U.data()[startTriangle]);
        auto M = &(_M.data()[startVertex]);
        auto H = &(iHandles.data()[startHandle]);
        auto MC = &(_MC.data()[startUVCoord]);
        auto GeoToUV = &(GeoToUV_.data()[startCorner]);

        perCCduplicates.clear();
        // assign handle opposite for this cc
        for (auto i = A; i < iHandleSizes[ccCount]; i += 2)
        {
            O[iHandles[i] - startSymbol * 3] = iHandles[i + 1] - startSymbol * 3;
            O[iHandles[i + 1] - startSymbol * 3] = iHandles[i] - startSymbol * 3;
        }

        T = 0;
        A = 0;
        N = 0;
        uvCount = 0;
        NTC = 0;

        V[0] = 0;
        V[1] = 1;
        V[2] = 2;

        O[1] = -1;
        O[2] = -1;

        // assign handle opposite for this cc
        for (auto i = startHandle; i < iHandleSizes[ccCount]; i += 2)
        {
            O[iHandles[i] - startSymbol * 3] = iHandles[i + 1] - startSymbol * 3;
            O[iHandles[i + 1] - startSymbol * 3] = iHandles[i] - startSymbol * 3;
        }

        // start connectivity decompression
        N = 2; // because we already added the first triangle        
        processedCorners.push_back(0); // caution here !!
        MarkVisitedCorners(0, T);

        // estimate 1st vertex
        decodeMainIndexAttributes(0, 0);
        M[0] = 1;
        if (hasSeparateUvIndex)
        {
            TC[0] = NTC;
            NTC++;
            uvSepDecodeWithPrediction(0, uvCount);
            uvCount++;
            MC[TC[0]] = 1;
            GeoToUV[V[0]].push_back(TC[0]);
        }

        // estimate third vertex and mark it as visited
        decodeMainIndexAttributes(1, 1);
        M[1] = 1;
        if (hasSeparateUvIndex)
        {
            TC[1] = NTC;
            NTC++;
            uvSepDecodeWithPrediction(1, uvCount);
            uvCount++;
            MC[TC[1]] = 1;
            GeoToUV[V[1]].push_back(TC[1]);
        }

        // estimate second vertex and mark it as visited
        decodeMainIndexAttributes(2, 2);
        M[2] = 1;
        if (hasSeparateUvIndex)
        {
            TC[2] = NTC;
            NTC++;
            uvSepDecodeWithPrediction(2, uvCount);
            uvCount++;
            MC[TC[2]] = 1;
            GeoToUV[V[2]].push_back(TC[2]);
        }

        // paint the 1st triangle and go to opposite corner
        U[0] = 1;

        // reinit N for decompressVertices
        N = 2;
        DecompressRec(0);
        DecodeVertex(_ovTable.p(mc), flag, mc, mN, countnotC, false, true);

        if (hasFID)
        {
            decodePerFaceAttributes();
        }

        // shift indices
        for (auto i = 0; i < (T + 1) * 3; ++i) {
            V[i] = V[i] + startVertex;
            TC[i] = TC[i] + startUVCoord;
        }

        if (cfg.deduplicate)
        {
            for (auto dup : perCCduplicates)
            {
                auto curCorner = dup.first;
                auto splitVtxToVertex = dup.second;

                V[curCorner] = splitVtxToVertex;
                auto next_c = curCorner;
                while (next_c = _ovTable.n(O[_ovTable.n(next_c)]),
                    next_c != curCorner && next_c >= 0) {
                    V[next_c] = splitVtxToVertex;
                }
                if (next_c < 0)
                {
                    next_c = curCorner;
                    while (next_c = _ovTable.p(O[_ovTable.p(next_c)]),
                        next_c != curCorner && next_c >= 0) {
                        V[next_c] = splitVtxToVertex;
                    }
                }
            }
        }

        // update start indices for next connected component
        startCorner = startCorner + (T + 1) * 3;

        if (startCorner < _ovTable.V.size()) {

            startTriangle = _ovTable.t(startCorner);
            startSymbol = startSymbol + T;
            startVertex = startVertex + N + 1;
            startHandle = startHandle + A;
            startUVCoord = startUVCoord + NTC;
            ccCount++;
        }
        processedCorners.clear();

    } while (startCorner < _ovTable.V.size());
}

void EBBasicDecoder::DecompressRec(int c)
{
    auto& ov = _ovTable;
    auto  C = &(iClers.data()[startSymbol]);
    auto  O = &(_ovTable.O.data()[startCorner]);
    auto  V = &(_ovTable.V.data()[startCorner]);
    auto  VertexToModeS = &(VertexToModeS_.data()[startVertex]);
    auto  M = &(_M.data()[startVertex]);
    auto  U = &(_U.data()[startTriangle]);

    //Loop builds triangle tree and zips it up
    do {
        //new triangle
        T++;
        U[ov.t(c)] = 1;
        //attach new triangle, link opposite corners
        O[c] = 3 * T;
        O[3 * T] = c;

        //enter vertex Ids for shared vertices
        V[3 * T + 1] = V[ov.p(c)];
        V[3 * T + 2] = V[ov.n(c)];

        //move corner to new triangle
        c = ov.n(O[c]);
        
        processedCorners.push_back(ov.p(c));
        switch (C[T - 1]) {
        case 'C':
            //C: left edge is free, store ref to new vertex
            O[ov.n(c)] = -1;
            V[3 * T] = ++N;
            //std::cout <<"C:" << c << " ; " << std::endl;
            MarkVisitedCorners(c, T);
            DecodeVertex(ov.p(c), flag, mc, mN, countnotC, true, false);
            flag = 1;
            mc = c;
            mN = N;
            break;
        case 'L':
            //L: orient free edge
            if (O[ov.n(c)] < 0) O[ov.n(c)] = -2;
            //check for handles, if non, try to zip
            //std::cout << "L:" << c << " ; " << std::endl;
            if (!CheckHandle(ov.n(c), false)) Zip(ov.n(c), false, false);
            MarkVisitedCorners(c, T);
            DecodeVertex(ov.p(c), flag, mc, mN, countnotC, false, false);

            break;
        case 'R':
            //R: orient free edge, check for handles, go left
            if (O[c] < 0) O[c] = -2;
            //std::cout << "R:" << c << " ; " << std::endl;
            if (!CheckHandle(c, true)) Zip(c, true, false);
            MarkVisitedCorners(c, T);
            DecodeVertex(ov.p(c), flag, mc, mN, countnotC, false, false);

            c = ov.n(c);
            break;
        case 'S':
            ZipS(c);
            MarkVisitedCorners(c, T);
            DecodeVertex(ov.p(c), flag, mc, mN, countnotC, false, false);

            VertexToModeS[V[ov.p(c)]] += 1;
            //S: recursion going right, then go left
            DecompressRec(c);
            c = ov.n(c);
            //if the triangle to the left was visited, then return
            if (O[c] >= 0) return;
            break;
        case 'E':
            //E: left and right edges are  free
            //std::cout << "E:" << c << " ; " << std::endl;
            if (O[c] < 0) O[c] = -2;
            if (O[ov.n(c)] < 0) O[ov.n(c)] = -2;
            //check for handles on the right
            CheckHandle(c, true);
            //check for handles on the left, if non, try to zip
            if (!CheckHandle(ov.n(c), false)) Zip(ov.n(c), false, true);
            MarkVisitedCorners(c, T);
            DecodeVertex(ov.p(c), flag, mc, mN, countnotC, false, false);
            //pop
            return;
            break;
        }
    } while (true);
}

void EBBasicDecoder::DecodeVertex(int cur_corner, bool& flag, int   mc, int   mN, int& countnotC, bool  isC, bool  isEnd) {
    auto& ov = _ovTable;
    auto  V = &(_ovTable.V.data()[startCorner]);
    auto  M = &(_M.data()[startVertex]);

    if (isEnd && hasSeparateUvIndex) {
        reconstructUV.push_back(cur_corner);
        if (!flag)
            goto LABEL_decodeUV;
    }

    if (flag) {
        if (!isC && !isEnd) countnotC++;
        if (isC || (countnotC == MAX_COUNT) || isEnd) {
            decodeMainIndexAttributes(ov.p(mc), mN);
            M[V[ov.p(mc)]] = 1;
            flag = 0;
            countnotC = 0;
            if (hasSeparateUvIndex)
            {
            LABEL_decodeUV:
                std::vector<int> decodeCorner;
                ReconstructUVConnectivity(decodeCorner);
                for (auto corner : decodeCorner) {
                    DecodeUVperVertex(corner, uvCount);
                }
            }

        }
    }
    if (!isEnd && hasSeparateUvIndex)
        reconstructUV.push_back(cur_corner);
    return;
}

void EBBasicDecoder::ReconstructUVConnectivity(std::vector<int>& decodeCorner)
{
    const auto& ov = _ovTable;
    auto G = &(_ovTable.positions.data()[startVertex]);
    auto O = &(_ovTable.O.data()[startCorner]);
    auto V = &(_ovTable.V.data()[startCorner]);
    auto D = &(_D.data()[startVertex]);             // dummies
    auto MC = &(_MC.data()[startUVCoord]);
    //auto OTC = &(_ovTable.OTC.data()[startCorner]);
    auto TC = &(_ovTable.TC.data()[startCorner]);
    auto GeoToUV = &(GeoToUV_.data()[startCorner]);

    for (int corner : reconstructUV) {
        const int corners[3] = { corner, ov.n(corner), ov.p(corner) };

        // do not process dummy triangles
        bool isDummy = (D[V[corners[0]]]) || (D[V[corners[1]]]) || (D[V[corners[2]]]);

        if (!isDummy) {
            for (int c = 0; c < 3; ++c) {
                const int cur_corner = corners[c];
                if (TC[cur_corner] >= 0) continue;
                int TCidx = NTC;
                if (GeoToUV[V[cur_corner]].size() == 0) {
                    TC[cur_corner] = TCidx;
                    GeoToUV[V[cur_corner]].push_back(TC[cur_corner]);
                }
                else {
                    int TCpos = UVvertices[uvPos++];
                    if (TCpos < GeoToUV[V[cur_corner]].size()) {
                        TCidx = GeoToUV[V[cur_corner]][TCpos];
                    }
                    else {
                        GeoToUV[V[cur_corner]].push_back(TCidx);
                    }
                    TC[cur_corner] = TCidx;
                }
                if (TCidx == NTC) {
                    NTC++;
                    decodeCorner.push_back(cur_corner);
                }
            }
        }
    }
    reconstructUV.clear();
}

void EBBasicDecoder::DecodeUVperVertex(int cur_corner, int& uvIdx)
{
    const auto& ov = _ovTable;
    auto G = &(_ovTable.positions.data()[startVertex]);
    auto O = &(_ovTable.O.data()[startCorner]);
    auto V = &(_ovTable.V.data()[startCorner]);
    auto D = &(_D.data()[startVertex]);             // dummies
    auto MC = &(_MC.data()[startUVCoord]);
    auto TC = &(_ovTable.TC.data()[startCorner]);

    MC[TC[cur_corner]] = 1;
    switch (cfg.uvPred) {
    case EBConfig::UvPred::NONE:
    {
        auto UV = &(_ovTable.uvcoords.data()[startUVCoord]);
        UV[TC[cur_corner]] = iUVCoords[startUVCoord + uvIdx];
    }
    break;
    case EBConfig::UvPred::STRETCH:
        uvSepDecodeWithPrediction(cur_corner, uvIdx);
        break;
    }
    uvIdx++;
}


//
bool EBBasicDecoder::CheckHandle(int c, bool isR)
{
    auto& ov = _ovTable;
    auto C = &(iClers.data()[startSymbol]);
    auto H = &(iHandles.data()[startHandle]);
    auto O = &(_ovTable.O.data()[startCorner]);
    auto V = &(_ovTable.V.data()[startCorner]);

    //check if this is a handle
    if (A >= iHandleSizes[ccCount] || c != (H[A + 1] - startSymbol * 3))
        return false;
    else {
        //link opposite corners
        O[c] = H[A] - startSymbol * 3;
        O[H[A] - startSymbol * 3] = c;

        //Check if the V table of the handle is updated
        std::vector<int> corners = { c,ov.n(c),ov.p(c) };
        for (int corner : corners) {
            int adjacentCorner = isR ? ov.n(O[ov.n(corner)]) : ov.p(O[ov.p(corner)]);
            if ((V[corner] < 0) && (V[adjacentCorner] > 0)) {
                V[corner] = V[adjacentCorner];
            }
        }

        //find corner of next free edge if any 
        int a = ov.p(c);
        while ((O[a] >= 0) && (a != (H[A] - startSymbol * 3)))
            a = ov.p(O[a]);

        //zip if found cw edge
        if (O[a] == -2)
            Zip(a, false, true);

        //find corner of next free edge if any
        a = ov.p(O[c]);
        while ((O[a] >= 0) && (a != c))
            a = ov.p(O[a]);

        //zip if found cw edge
        if (O[a] == -2)
            Zip(a, false, true);

        //next handle
        A += 2;
        return true;
    }
}

//
void EBBasicDecoder::Zip(int c, bool isR, bool isE)
{
    auto& ov = _ovTable;
    auto O = &(_ovTable.O.data()[startCorner]);
    auto V = &(_ovTable.V.data()[startCorner]);
    auto VertexToModeS = &(VertexToModeS_.data()[startVertex]);
    auto VertexToCorner = &(VertexToCorner_.data()[startVertex]);

    int centerC = isR ? ov.n(c) : ov.p(c);
    int centerVertex = V[centerC];
    int b = isR ? ov.p(c) : ov.n(c);
    //search for free edge
    if (VertexToModeS[centerVertex] > 1) {
        if (OrderS[OrderSCount] <= VertexToCorner[centerVertex].size()) {
            b = isR ? ov.n(VertexToCorner[centerVertex][OrderS[OrderSCount]]) : ov.p(VertexToCorner[centerVertex][OrderS[OrderSCount]]);
            while (O[b] >= 0) {
                b = isR ? ov.p(O[b]) : ov.n(O[b]);
            }
        }
        else {//out of range
            b = (OrderS[OrderSCount] + ccCount) * 3 - startCorner;
            std::vector<int> corners = { b,ov.n(b),ov.p(b) };
            for (int corner : corners) {
                if (O[corner] < 0) b = corner;
            }
        }
        OrderSCount++;
    }
    else if (VertexToModeS[centerVertex] == 1) {
        int center = centerC;
        while (O[b] >= 0 && O[b] != c) {
            b = isR ? ov.p(O[b]) : ov.n(O[b]);
            int center_ = isR ? ov.p(b) : ov.n(b);
            if (center_ < center) center = center_;
        }
        if (VertexToCorner[centerVertex][0] == center) {
            b = isR ? ov.n(VertexToCorner[centerVertex][1]) : ov.p(VertexToCorner[centerVertex][1]);
        }
        else {
            b = isR ? ov.n(VertexToCorner[centerVertex][0]) : ov.p(VertexToCorner[centerVertex][0]);
        }
        while (O[b] >= 0 && O[b] != c) {
            b = isR ? ov.p(O[b]) : ov.n(O[b]);
        }
    }
    else {
        while (O[b] >= 0 && O[b] != c) {
            b = isR ? ov.p(O[b]) : ov.n(O[b]);
        }
    }

    //link opposite corners
    O[c] = b; O[b] = c;
    
    //update the vertex
    if (isR) {
        int a = ov.n(c);
        V[ov.n(a)] = V[ov.n(b)];
    }
    else {
        int a = ov.p(c);
        V[ov.p(a)] = V[ov.p(b)];
    }

    if (isE) {
        //try to zip the right edge of E
        c = ov.p(c);
        if (O[c] == -2)
            Zip(c, false, true);
    }
}

void EBBasicDecoder::ZipS(int c) {
    auto& ov = _ovTable;
    auto O = &(_ovTable.O.data()[startCorner]);
    auto V = &(_ovTable.V.data()[startCorner]);
    if (MarkingS[MarkingSCount] > 0) {
        int p = ov.n(c);
        for (int count = 0; count < MarkingS[MarkingSCount]; count++) {
            while ((O[ov.n(p)] > 0) && (O[ov.n(p)] < c)) {
                p = ov.n(O[ov.n(p)]);
            }
            p = ov.p(p);
        }
        V[ov.p(c)] = V[p];
    }
    else {
        //boundary
        int boundary = OrderBoundary[OrderBoundaryCount];
        OrderBoundaryCount++;
        V[ov.p(c)] = V[(boundary + ccCount) * 3 - startCorner];
    }
    MarkingSCount++;
}

void EBBasicDecoder::MarkVisitedCorners(const int c, const int T) {
    auto& ov = _ovTable;
    auto O = &(_ovTable.O.data()[startCorner]);
    auto V = &(_ovTable.V.data()[startCorner]);
    auto VertexToCorner = &(VertexToCorner_.data()[startVertex]);

    std::vector<int> corners = { c,ov.n(c),ov.p(c) };
    for (int corner : corners) {
        bool left = (O[ov.p(corner)] < 0) || (O[ov.p(corner)] > corner);
        bool right = (O[ov.n(corner)] < 0) || (O[ov.n(corner)] > corner);
        if (left && right && (VertexToCorner[V[corner]].size() < 5)) VertexToCorner[V[corner]].push_back(corner);
    }
}

//
void EBBasicDecoder::decodeMainIndexAttributes(int c, int v)
{
    const auto V = &(_ovTable.V.data()[startCorner]);
    const bool predictUVs = (!hasSeparateUvIndex) && (iUVCoords.size() != 0);

    bool dispdup = false;
    if (cfg.deduplicate && isVertexDup.size())
    {
        if (isVertexDup[Vcur++])
        {
            auto splitIdx = iDuplicateSplitVertexIdx[Dcur++];
            auto dupIt = processedDupIdx.find(splitIdx);
            if (dupIt != processedDupIdx.end())
            {
                perCCduplicates.push_back(std::make_pair(c, dupIt->second));
                posSkipDup++; //?
                auto G = &(_ovTable.positions.data()[startVertex]);
                G[V[c]] = _ovTable.positions[dupIt->second];
                if (predictUVs)
                {
                    auto UV = &(_ovTable.uvcoords.data()[startVertex]);
                    UV[V[c]] = _ovTable.uvcoords[dupIt->second];
                }
                dispdup = true;
            }
            else
            {
                processedDupIdx[splitIdx] = V[c] + startVertex;
            }
        }
    }

    if (!dispdup) {
        // positions
        switch (cfg.posPred) {
        case EBConfig::PosPred::NONE:
        {
            auto G = &(_ovTable.positions.data()[startVertex]);
            G[V[c]] = iVertices[startVertex + v];
        }
        break;
        case EBConfig::PosPred::MPARA:
            posDecodeWithPrediction(c, v);
            break;
        }
        // UVCoords
        if (predictUVs) {
            switch (cfg.uvPred) {
            case EBConfig::UvPred::NONE:
            {
                auto UV = &(_ovTable.uvcoords.data()[startVertex]);
                UV[V[c]] = iUVCoords[startVertex + v];
            }
            break;
            case EBConfig::UvPred::STRETCH:
                uvDecodeWithPrediction(c, v);
                break;
            }
        }
    }
    else {
        auto M = &(_M.data()[startVertex]);
        M[V[c]] = 1;
    }
}

//
void EBBasicDecoder::uvSepDecodeWithPrediction(int c, int uvIdx)
{
    const auto& OV = _ovTable;
    const auto OTC = &(_ovTable.OTC.data()[startCorner]);
    const auto O = &(_ovTable.O.data()[startCorner]);
    const auto TC = &(_ovTable.TC.data()[startCorner]);
    const auto MC = &(_MC.data()[startUVCoord]);
    auto UV = &(_ovTable.uvcoords.data()[startUVCoord]);

    // following may be deltas
    auto& uv = iUVCoords[startUVCoord + uvIdx - uvSvalueIdx];

    bool hasUVn = TC[OV.n(c)] >= 0 && MC[TC[OV.n(c)]];
    bool hasUVp = TC[OV.p(c)] >= 0 && MC[TC[OV.p(c)]];

    int predC = c;
    int minn = (hasUVn)+(hasUVp);
    if (!hasUVn || !hasUVp)
    {
        auto altC = c;
        while ((O[OV.n(altC)] > 0) && (TC[OV.n(O[OV.n(altC)])] == TC[c]))
        {
            altC = OV.n(O[OV.n(altC)]);
            if (altC == c) break;
            const bool hasUVna = TC[OV.n(altC)] >= 0 && MC[TC[OV.n(altC)]];
            const bool hasUVpa = TC[OV.p(altC)] >= 0 && MC[TC[OV.p(altC)]];
            int curn = (hasUVna)+(hasUVpa);
            if (curn > minn)
            {
                predC = altC;
                minn = curn;
                hasUVn = hasUVna;
                hasUVp = hasUVpa;
                if (minn == 2) break;
            }
        }
    }

    // use a separate table for start and dummy vertices.. then less unique symbols
    if (!hasUVn && !hasUVp)
    {
        UV[TC[predC]] = sUVCoords[uvSvalueIdx++];
        return;
    }
    else if (!hasUVn)
    {
        UV[TC[predC]] = uv + UV[TC[OV.p(predC)]];
    }
    else if (!hasUVp)
    {
        UV[TC[predC]] = uv + UV[TC[OV.n(predC)]];
    }
    else
    {
        int  count = 0;
        int  altC = predC;
        Vec2 predUV(0, 0);
        bool first = true;
        DVec2 firstestUV(0, 0);
        bool flag = false;

        do {
            Vec2 estUV(0, 0);
            if ((TC[OV.p(altC)] >= 0) && (TC[OV.n(altC)] >= 0) &&
                (MC[TC[OV.p(altC)]] > 0) && (MC[TC[OV.n(altC)]] > 0))
            {
                predictUV(altC, estUV, firstestUV, TC, TC[predC], false, first);
                predUV += estUV;
                ++count;
            }
            if ((O[OV.n(altC)] > 0) && (TC[OV.n(O[OV.n(altC)])] == TC[c])) {
                altC = OV.n(O[OV.n(altC)]);
            }
            else {
                break;
            }
            first = false;
        } while (altC != c);
        if (count > 0) {
            predUV = round(predUV / float(count));
            UV[TC[predC]] = predUV + uv;
        }
    }
}

//
void EBBasicDecoder::predictUV(const int   c,
    Vec2& predUV,
    DVec2& firstpredUV,
    const int* indices,
    const int   v,
    bool        predWithDummies,
    bool        first,
    bool        prevIsDummy) {
    auto& ov = _ovTable;
    auto        G = &(_ovTable.positions.data()[startVertex]);
    auto        V = &(_ovTable.V.data()[startCorner]);
    auto        UV = &(_ovTable.uvcoords.data()[hasSeparateUvIndex ? startUVCoord : startVertex]);
    const auto& IDX = indices;
    auto        O = &(_ovTable.O.data()[startCorner]);
    auto        M = &(_M.data()[startVertex]);
    auto        D = &(_D.data()[startVertex]);
    auto        MC = &(_MC.data()[startUVCoord]);

    // accumulate uv predictions
    const DVec2 uvPrev = UV[IDX[ov.p(c)]];
    const DVec2 uvNext = UV[IDX[ov.n(c)]];
    const DVec3 gPrev = G[V[ov.p(c)]];
    const DVec3 gNext = G[V[ov.n(c)]];
    const DVec3 gCurr = G[V[c]];

    const DVec3 gNgP = gPrev - gNext;
    const DVec3 gNgC = gCurr - gNext;
    const DVec2 uvNuvP = uvPrev - uvNext;
    const double     gNgP_dot_gNgC = dotDVec3(gNgP, gNgC);
    const double     d2_gNgP = dotDVec3(gNgP, gNgP);
    if (d2_gNgP > 0) {
        const DVec2 uvProj = uvNext + uvNuvP * (gNgP_dot_gNgC / d2_gNgP);
        const DVec3 gProj = gNext + gNgP * (gNgP_dot_gNgC / d2_gNgP);
        const double     d2_gProj_gCurr = dotDVec3(gCurr - gProj, gCurr - gProj);
        const DVec2 uvProjuvCurr = DVec2(uvNuvP.y, -uvNuvP.x) * std::sqrt(d2_gProj_gCurr / d2_gNgP);
        const DVec2 predUV0(uvProj + uvProjuvCurr);
        const DVec2 predUV1(uvProj - uvProjuvCurr);
        if (first) {
            //the first triangle
            bool useOpp = false;
            bool flag = false;
            if (hasSeparateUvIndex) {
                // if hasUV and separate table
                if ((O[c] >= 0) && (IDX[O[c]] >= 0)) {
                    if (MC[IDX[O[c]]] > 0) {
                        flag = true;
                    }
                }
            }
            else {

                if ((O[c] >= 0) && (IDX[O[c]] >= 0)) {
                    if ((M[IDX[O[c]]] > 0) && (!D[IDX[O[c]]])) { flag = true; }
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
                DVec2 predUVd = (iOrientations[orientationIdx++]) ? predUV0 : predUV1;
                predUV = DVec2(std::round(predUVd.x), std::round(predUVd.y));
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
        if (predWithDummies) {
            predUV = prevIsDummy ? UV[IDX[ov.n(c)]] : UV[IDX[ov.p(c)]];
        }
        else {
            predUV = (Vec2(UV[IDX[ov.n(c)]]) + Vec2(UV[IDX[ov.p(c)]])) / 2.0f;
            predUV = Vec2(std::round(predUV.x), round(predUV.y));
        }
    }
}

//
void EBBasicDecoder::posDecodeWithPrediction(int c, int v)
{
    const auto MAX_PARALLELOGRAMS = 6;
    auto& ov = _ovTable;
    auto  G = &(_ovTable.positions.data()[startVertex]); // use CC shifting
    auto  UV = &(_ovTable.uvcoords.data()[startVertex]);  // use CC shifting
    auto  O = &(_ovTable.O.data()[startCorner]);         // use CC shifting
    auto  V = &(_ovTable.V.data()[startCorner]);         // use CC shifting
    auto  M = &(_M.data()[startVertex]);                 // use CC shifting
    auto  D = &(_D.data()[startVertex]);                 // use CC shifting

    if ((v == 0) || D[V[c]])                   // if start point or dummy point
    {
        if (v == 0)
            G[0] = sVertices[posSvalueIdx++];  // reads the separate table for start vertex
        else
            posSkipNum++;                      // or skip and we track the number of skipped dummy points

        M[V[c]] = 1; // redundant if no post traversal
        return;
    }

    // Otherwise, reads the value for this vertex, may be delta or prediction residuals
    // Reading values successively (as they were pushed back) - to be checked in standard version if V[c] != v is possible ??
    auto& pos = iVertices[startVertex + v - posSvalueIdx - posSkipNum - posSkipDup];

    switch (v) {
    case 1:                                          // delta
    case 2:                                          // delta
        G[v] = G[v - 1] + pos; break;
    default:                                        // multi-parallelogram 
        int count = 0;
        bool last = false;
        DVec3 predPos(0,0,0);
        auto altC = c;
        auto prevIsDummy = D[V[ov.p(c)]];
        // loop through corners attached to the current vertex
        do
        {
            if (count >= MAX_PARALLELOGRAMS) break;
            if ((O[altC] >= 0) &&
                ((V[O[altC]] >= 0) && (V[ov.p(altC)] >= 0) && (V[ov.n(altC)] >= 0)) &&
                ((!D[V[O[altC]]]) && (!D[V[ov.p(altC)]]) && (!D[V[ov.n(altC)]])) &&
                ((M[V[O[altC]]] > 0) && (M[V[ov.p(altC)]] > 0) && (M[V[ov.n(altC)]] > 0)))
            {
                const auto estG = G[V[ov.p(altC)]] + G[V[ov.n(altC)]] - G[V[O[altC]]];
                predPos += estG;
                ++count;
            }
            if (O[ov.n(altC)] > 0) {
                altC = ov.n(O[ov.n(altC)]);
            }
            else {
                break;
            }
        } while (altC != c);

        if (count > 0)                              // use parallelogram prediction when possible
            predPos = round(predPos / double(count));
        else                                        // or fallback to delta with available values
            predPos = prevIsDummy ? G[V[ov.n(c)]] : G[V[ov.p(c)]];
        DVec3 pos0 = pos;
        DVec3 pred = predPos;
        auto iVertices0 = pos0 + pred;
        //G[V[c]] = predPos + pos;                       // store the reconstructed value = prediction + residual
        G[V[c]] = iVertices0;                       // store the reconstructed value = prediction + residual
    } // end of switch
    M[V[c]] = 1;// redundant if no post traversal
}

//
void EBBasicDecoder::uvDecodeWithPrediction(int c, int v) {
    auto& ov = _ovTable;
    auto  G = &(_ovTable.positions.data()[startVertex]);
    auto  UV = &(_ovTable.uvcoords.data()[startVertex]);
    auto  O = &(_ovTable.O.data()[startCorner]);
    auto  V = &(_ovTable.V.data()[startCorner]);
    auto  M = &(_M.data()[startVertex]);
    auto  D = &(_D.data()[startVertex]);

    // use a separate table for start and dummy vertices
    if ((v == 0) || D[V[c]]) {
        if (v == 0) UV[v] = sUVCoords[uvSvalueIdx++];
        else uvSkipNum++;
        return;
    }

    // following may be deltas
    auto& uv = iUVCoords[startVertex + v - uvSvalueIdx - uvSkipNum - posSkipDup];

    switch (v) {
    case 0:  // global
        UV[v] = uv;
        break;
    case 1:  // delta
    case 2:  // delta
        UV[v] = UV[v - 1] + uv;
        break;
    default:  // parallelogram
        const Vec3& prev = G[V[ov.p(c)]];
        const Vec3& next = G[V[ov.n(c)]];
        const auto& prevIsDummy = D[V[ov.p(c)]];
        const auto& nextIsDummy = D[V[ov.n(c)]];
        if (prevIsDummy || nextIsDummy) {
            // multi stretch prediction for positions
            int       count = 0;
            bool      last = false;
            //Vec3 predPos(0);
            Vec3 predPos(0.0f, 0.0f, 0.0f);

            auto      altC = c;
            // loop through corners attached to the current vertex
            do {
                if (count >= 1) break;  // no multiple predictions yet stop on first
                // break on max count ?
                if ((c != altC)
                    && (D[V[altC]])) {  // stop after looping in both directions or if a complete turn achieved
                    if (last) break;
                    altC = c;
                    last = true;
                }
                else {
                    // ensure that p.n from altC with same V[altC] are already decoded and are not dummies
                    const auto& PaltCIsDummy = D[V[ov.p(altC)]];
                    const auto& NaltCIsDummy = D[V[ov.n(altC)]];
                    if (((!PaltCIsDummy) && (!NaltCIsDummy))
                        && ((M[V[ov.p(altC)]] > 0) && (M[V[ov.n(altC)]] > 0))) {
                        Vec2  estUV(0, 0);
                        DVec2 firstestUV(0, 0);
                        predictUV(altC, estUV, firstestUV, V, V[c], true, true, prevIsDummy);
                        UV[V[c]] = round(estUV) + uv;
                        ++count;
                    }
                }
                // swing right or left
                if (last) {
                    if (O[ov.n(altC)] > 0) {
                        altC = ov.n(O[ov.n(altC)]);
                    }
                    else {
                        break;
                    }
                }
                else {
                    if (O[ov.p(altC)] > 0) {
                        altC = ov.p(O[ov.p(altC)]);
                    }
                    else {
                        break;
                    }
                }
            } while (altC != c);
            if (count == 0)  // nok !!
            {
                Vec2 predUV = prevIsDummy ? UV[V[ov.n(c)]] : UV[V[ov.p(c)]];
                UV[V[c]] = predUV + uv;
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
                if (((!D[V[ov.p(altC)]]) && (!D[V[ov.n(altC)]]))
                    && ((M[V[ov.p(altC)]] > 0) && (M[V[ov.n(altC)]] > 0))) {
                    predictUV(altC, estUV, firstestUV, V, V[c], false, first);
                    predUV += estUV;
                    ++count;
                }
                if (O[ov.n(altC)] > 0) {
                    altC = ov.n(O[ov.n(altC)]);
                }
                else {
                    break;
                }
                first = false;
            } while (altC != c);

            if (count > 0) {
                predUV = round(predUV / float(count));
                UV[V[c]] = predUV + uv;
            }
        }
        break;
    };
}



//
void EBBasicDecoder::decodeSeparateIndexAttributes(void)
{
    const auto& ov = _ovTable;
    auto G = &(_ovTable.positions.data()[startVertex]);
    auto O = &(_ovTable.O.data()[startCorner]);
    auto V = &(_ovTable.V.data()[startCorner]);
    auto D = &(_D.data()[startVertex]);             // dummies
    auto MC = &(_MC.data()[startUVCoord]);
    auto OTC = &(_ovTable.OTC.data()[startCorner]);
    auto TC = &(_ovTable.TC.data()[startCorner]);

    std::vector<int> uvCcStartCorners(1, 0); // extended set of start corners beyond the 0 starting point

    for (auto corner : processedCorners)
    {
        const int corners[3] = { corner, ov.n(corner), ov.p(corner) };

        // do not process dummy triangles
        bool isDummy = (D[V[corners[0]]]) || (D[V[corners[1]]]) || (D[V[corners[2]]]);
        if (isDummy)
        { // no need to assign TC index on dummy triangles
            OTC[corners[0]] = 0;
            OTC[corners[1]] = 0;
            OTC[corners[2]] = 0;
            continue;
        }
        const int src_face_id = ov.t(corner);
        for (int c = 0; c < 3; ++c) {
            const int cur_corner = corners[c];
            const int opp_corner = O[cur_corner];
            bool isOppDummy = (D[V[opp_corner]]);
            if (isOppDummy) continue;
            const int opp_face_id = ov.t(opp_corner);
            // encode only one side 
            if (opp_face_id < src_face_id) continue;
        }
    }

    NTC = 0;
    for (auto corner : processedCorners)
    {
        const int corners[3] = { corner, ov.n(corner), ov.p(corner) };
        for (int c = 0; c < 3; ++c) {
            const int cur_corner = corners[c];
            if (TC[cur_corner] >= 0) continue;
            if (OTC[cur_corner] >= 0) continue;
            const auto newTC = NTC++;
            TC[cur_corner] = newTC;
            // swing to right most extent 
            auto movC = cur_corner;
            while (OTC[ov.n(movC)] == -1)
            {
                movC = ov.n(O[ov.n(movC)]);
                TC[movC] = newTC;
                if (movC == cur_corner) break;
            }
            // then the other side
            movC = cur_corner;
            while (OTC[ov.p(movC)] == -1)
            {
                movC = ov.p(O[ov.p(movC)]);
                TC[movC] = newTC;
                if (movC == cur_corner) break;
            }
        }
    }

    _uvCornerTable.V = _ovTable.TC;
    auto uvIdx = 0;

    { // default EB_TRAVERSAL
        for (auto corner : processedCorners)
        {
            const int corners[3] = { corner, ov.n(corner), ov.p(corner) };
            for (int i = 0; i < 3; ++i) {
                const int cur_corner = corners[i];
                if ((TC[cur_corner] < 0) || MC[TC[cur_corner]] > 0) continue;
                MC[TC[cur_corner]] = 1;
                switch (cfg.uvPred) {
                case EBConfig::UvPred::NONE:
                {
                    auto UV = &(_ovTable.uvcoords.data()[startUVCoord]);
                    UV[TC[cur_corner]] = iUVCoords[startUVCoord + uvIdx];
                }
                break;
                case EBConfig::UvPred::STRETCH:
                    uvSepDecodeWithPrediction(cur_corner, uvIdx);
                    break;
                }
                uvIdx++;
            }
        }
    }

}


//
void EBBasicDecoder::decodePerFaceAttributes(void)
{
    const auto& ov = _ovTable;
    auto G = &(_ovTable.positions.data()[startVertex]);
    auto O = &(_ovTable.O.data()[startCorner]);
    auto V = &(_ovTable.V.data()[startCorner]);
    auto D = &(_D.data()[startVertex]);             // dummies
    auto MC = &(_MC.data()[startUVCoord]);
    auto OTC = &(_ovTable.OTC.data()[startCorner]);
    auto TC = &(_ovTable.TC.data()[startCorner]);

    auto ID = &(ov.ids.data()[startTriangle]);

    int prev = prevFid;
    auto startTriangle = ov.t(startCorner);
    for (auto corner : processedCorners)
    {
        const int corners[3] = { corner, ov.n(corner), ov.p(corner) };
        // do not process dummy triangles
        bool isDummy = (D[V[corners[0]]]) || (D[V[corners[1]]]) || (D[V[corners[2]]]);
        if (!isDummy)
        {
            const int tri = ov.t(corner);

            const bool isSame = iFidsIdIsDifferent[curFidIsDifferent++];

            if (isSame)
            {
                _ovTable.ids[startTriangle + tri] = prev;
                UF[startTriangle + tri] = 1;
                continue;
            }

            // use _UF and shift 
            bool decodedFacing = UF[startTriangle + ov.t(O[corners[0]])];
            bool decodedRight = UF[startTriangle + ov.t(O[corners[1]])];
            bool decodedLeft = UF[startTriangle + ov.t(O[corners[2]])];
            int faceIdFacing = decodedFacing ? ID[ov.t(O[corners[0]])] : -1;
            int faceIdRight = decodedRight ? ID[ov.t(O[corners[1]])] : -1;
            int faceIdLeft = decodedLeft ? ID[ov.t(O[corners[2]])] : -1;

            for (auto k = 0; k < 3; k++)
            {
                auto dec = (k == 0) ? decodedRight : ((k == 1) ? decodedLeft : decodedFacing);
                if (!dec)
                {
                    // initialise a starting "rotating corner" as a corner of the non encoded
                    // adjacent triangle (R for k==0, L if k==1, F if k==2) 
                    auto rc = O[corners[(k + 1) % 3]];
                    // then start looping through adjacent triangles, swinging around a first 
                    // corner shared with the triangle we are encoding
                    rc = O[ov.n(rc)];
                    // stopping if an encoded triangle is found, or if the analyzed face is one of 
                    // the 3 original R,L,F triangles
                    while (rc != ov.p(O[corners[(k) % 3]]) && !UF[startTriangle + ov.t(rc)])
                    {
                        rc = O[ov.n(rc)];
                    }
                    if (!UF[startTriangle + ov.t(rc)])
                    {
                        // if no encoded face found, then swing around the other shared corners
                        rc = O[corners[(k + 1) % 3]];
                        rc = O[ov.p(rc)];
                        while (rc != ov.n(O[corners[(k + 2) % 3]]) && !UF[startTriangle + ov.t(rc)])
                        {
                            rc = O[ov.p(rc)];
                        }
                    }
                    auto newDecoded = UF[startTriangle + ov.t(rc)] ? ID[ov.t(rc)] : -1;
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

            UF[startTriangle + tri] = 1;
            int fid = -1;
            if ((fid < 0) && decodedRight)
            {
                if (iFaceIdIsRight[curFidIsRight++])
                    fid = faceIdRight;
            }
            if ((fid < 0) && decodedLeft && (faceIdLeft != faceIdRight))
            {
                if (iFaceIdIsLeft[curFidIsLeft++])
                    fid = faceIdLeft;
            }
            if ((fid < 0) && decodedFacing && (faceIdFacing != faceIdRight) && (faceIdFacing != faceIdLeft))
            {
                if (iFaceIdIsFacing[curFidIsFacing++]) {
                    fid = faceIdFacing;
                }

            }
            if (fid < 0)
                fid = iNotPredictedFaceId[curFidNotPredicted++];
            _ovTable.ids[startTriangle + tri] = fid;
            UF[startTriangle + tri] = 1;
            prev = fid;
        }
    }
    prevFid = prev;
}



void EBBasicDecoder::postProcess(Model& decoded)
{
    const auto& G = _ovTable.positions;
    const auto& UV = _ovTable.uvcoords;
    auto& V = _ovTable.V;
    auto& TC = _ovTable.TC;

    std::vector<bool> trimask = std::vector<bool>(numOfTriangles, true);

    // mark triangles to be discarded and modify indices...
    int dummy_count = iDummyVertices.size();

    std::vector<int> dc = std::vector<int>(dummy_count);
    copy(iDummyVertices.begin(), iDummyVertices.end(), dc.begin());

    for (int i = 0; i < dummy_count; i++) {
        for (int j = 0; j < numOfTriangles; j++) {
            if (trimask[j] == false)
                continue;
            if ((V[3 * j] == dc[i]) || (V[3 * j + 1] == dc[i]) || (V[3 * j + 2] == dc[i]))
                trimask[j] = false;
            else {
                for (int k = 0; k < 3; k++) {
                    if (V[3 * j + k] > dc[i])
                        V[3 * j + k] -= 1;
                }
            }
        }
        for (int j = i + 1; j < dummy_count; j++) {
            dc[j] -= 1;
        }
    }

    // now populate the mesh...
    if (dummy_count > 0) {
        int from = 0;
        int to;
        for (int i = 0; i < dummy_count; i++) {
            to = iDummyVertices[i];
            for (int j = from; j < to; j++) {
                const auto& pos = G[j];
                decoded.vertices.push_back(pos.x);
                decoded.vertices.push_back(pos.y);
                decoded.vertices.push_back(pos.z);
                if (!hasSeparateUvIndex && (UV.size() != 0)) {
                    const auto& uv = UV[j];
                    decoded.uvcoords.push_back(uv.x);
                    decoded.uvcoords.push_back(uv.y);
                }
            }
            from = to + 1;
        }
        if (from < numOfVertices) {
            to = numOfVertices;
            for (int j = from; j < to; j++) {
                const auto& pos = G[j];
                decoded.vertices.push_back(pos.x);
                decoded.vertices.push_back(pos.y);
                decoded.vertices.push_back(pos.z);
                if (!hasSeparateUvIndex && (UV.size() != 0)) {
                    const auto& uv = UV[j];
                    decoded.uvcoords.push_back(uv.x);
                    decoded.uvcoords.push_back(uv.y);
                }
            }
        }
    }
    else {
        for (int i = 0; i < numOfVertices; i++) {
            const auto& pos = G[i];
            decoded.vertices.push_back(pos.x);
            decoded.vertices.push_back(pos.y);
            decoded.vertices.push_back(pos.z);
            if (!hasSeparateUvIndex && (UV.size() != 0)) {
                const auto& uv = UV[i];
                decoded.uvcoords.push_back(uv.x);
                decoded.uvcoords.push_back(uv.y);
            }
        }
    }

    if (hasSeparateUvIndex) {
        for (int i = 0; i < numOfUVCoords; i++) {
            const auto& uv = UV[i];
            decoded.uvcoords.push_back(uv.x);
            decoded.uvcoords.push_back(uv.y);
        }
    }
    for (int i = 0; i < numOfTriangles; i++) {
        if (trimask[i]) {
            decoded.triangles.push_back(V[3 * i + 0]);
            decoded.triangles.push_back(V[3 * i + 1]);
            decoded.triangles.push_back(V[3 * i + 2]);
            if (hasSeparateUvIndex) {
                decoded.trianglesuv.push_back(TC[3 * i + 0]);
                decoded.trianglesuv.push_back(TC[3 * i + 1]);
                decoded.trianglesuv.push_back(TC[3 * i + 2]);
            }
        }
    }

    if (cfg.deduplicate)
    {
        // remove duplicate vertices
        int idx = 0;
        int unref = 0;
        std::vector<int> mapping(decoded.vertices.size() / 3, -1);
        for (int i = 0; i < decoded.triangles.size(); ++i) {
            if (mapping[decoded.triangles[i]] < 0)
            {
                mapping[decoded.triangles[i]] = idx++;
            }
        }
        for (int i = 0; i < decoded.triangles.size(); ++i) {
            decoded.triangles[i] = mapping[decoded.triangles[i]];
        }
        std::vector<float> newVertices(decoded.vertices.size());
        std::vector<float> newUVCoords(decoded.uvcoords.size());
        for (int i = 0; i < mapping.size(); ++i) {
            if (mapping[i] >= 0)
            {
                newVertices[3 * mapping[i] + 0] = decoded.vertices[3 * i + 0];
                newVertices[3 * mapping[i] + 1] = decoded.vertices[3 * i + 1];
                newVertices[3 * mapping[i] + 2] = decoded.vertices[3 * i + 2];
                if (!hasSeparateUvIndex) {
                    newUVCoords[2 * mapping[i] + 0] = decoded.uvcoords[2 * i + 0];
                    newUVCoords[2 * mapping[i] + 1] = decoded.uvcoords[2 * i + 1];
                }
            }
        }
        newVertices.resize(3 * idx);
        std::swap(decoded.vertices, newVertices);
        if (!hasSeparateUvIndex)
        {
            newUVCoords.resize(2 * idx);
            std::swap(decoded.uvcoords, newUVCoords);
        }
    }
}

// Converts a single unsigned integer symbol back to a signed value.
int32_t ConvertSymbolToSignedInt(uint32_t val) {
    const bool is_positive = !static_cast<bool>(val & 1);
    val >>= 1;
    if (is_positive) {
        return (val);
    }
    int32_t ret = (val);
    ret = -ret - 1;
    return ret;
}


bool ModelConverter::convertCTMeshToModel(const CTMesh& input, Model& output)
{
    auto numpts = input.positions.size();

    if (numpts < 3) // nothing to do, no mesh
        return false;

    const bool hasNormal = input.normals.size() == numpts;
    const bool hasColor = input.colors.size() == numpts;
    const bool hasUvCoord = input.uvcoords.size() == numpts;

    output.vertices.resize(3 * numpts);
    if (hasUvCoord)
        output.uvcoords.resize(2 * numpts);
    if (hasColor)
        output.colors.resize(3 * numpts);
    if (hasNormal)
        output.normals.resize(3 * numpts);

    const auto& G = input.positions;
    for (int i = 0; i < G.size(); i++) {
        const auto& p = G[i];
        output.storePosition(i, G[i]);
        if (hasUvCoord)
            output.storeUv(i, input.uvcoords[i]);
        if (hasColor)
            output.storeColor(i, input.colors[i]);
        if (hasNormal)
            output.storeNormal(i, input.normals[i]);
    }

    const auto& V = input.V;
    for (int i = 0; i < V.size() / 3; i++) {
        output.triangles.push_back(V[3 * i]);
        output.triangles.push_back(V[3 * i + 1]);
        output.triangles.push_back(V[3 * i + 2]);
    }

    return true;
}


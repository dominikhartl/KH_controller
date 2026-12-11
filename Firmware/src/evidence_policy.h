#pragma once
#include <cstddef>
constexpr size_t EVIDENCE_RESERVE=32768, EVIDENCE_FILE_LIMIT=128*1024;
inline bool evidenceCanAppend(size_t size,size_t length,size_t freeBytes) {
 return length>0 && length<=EVIDENCE_FILE_LIMIT && size<=EVIDENCE_FILE_LIMIT-length && freeBytes>=EVIDENCE_RESERVE+length;
}
inline bool evidenceWriteComplete(size_t before,size_t requested,size_t written,size_t after) {
 return written==requested && after==before+requested;
}

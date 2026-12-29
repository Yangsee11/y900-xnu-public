#ifndef TB322FC_ROOT_PARTITION
#define TB322FC_ROOT_PARTITION "unixnu"
#endif
// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
// Shared production parser. Requires hostRead4k, SHA256, diagnostics and C memory primitives.
// ---- LUN 0 GPT and the root-image manifest -------------------------------------------------
struct RootWindow {
  char name[32];
  uint64_t offset;   // bytes from the start of unixnu
  uint64_t size;     // bytes
  uint8_t sha256[32];
};

struct RootLayout {
  uint64_t userdataFirst, userdataLast;   // 4096-byte LBAs on LUN 0
  uint64_t imageBytes;                    // size of the flashed root image from the manifest (0 when none)
  uint64_t gptEntriesLba;                 // GPT facts recorded for the persistent store's before/after comparison
  uint32_t gptHeaderCrc, gptEntriesCrc, gptEntryCount;
  uint32_t windows;
  RootWindow window[4];
  uint32_t objects;                       // version 2: data the kernel reads itself (policy tables, firmware)
  RootWindow object[4];
  uint32_t manifestStatus;                // 0 ok, 1 no manifest magic, 2 bad version/count, 3 hash, 4 bounds, 5 names, 6 overlap, 7 attributes
  uint32_t magic0, magic1;                // first 8 bytes of the partition's first block
  uint32_t ext4Magic;                     // 16 bits at byte 1080 of the partition (0xef53 on Linux ext4)
  uint32_t ext4Blocks;                    // s_blocks_count_lo at byte 1028
};

static uint8_t *gScratch;

static uint32_t le32 (const uint8_t *at)
{
  return uint32_t (at[0]) | (uint32_t (at[1]) << 8) | (uint32_t (at[2]) << 16) | (uint32_t (at[3]) << 24);
}

static uint64_t le64 (const uint8_t *at)
{
  return uint64_t (le32 (at)) | (uint64_t (le32 (at + 4)) << 32);
}

// GPT uses the reflected IEEE CRC32 polynomial. The header CRC field is zero
// during its own checksum; array CRC covers exactly count * entrySize bytes.
static uint32_t rootCrc32 (const uint8_t *data, size_t bytes, bool header = false)
{
  uint32_t crc = 0xffffffffU;
  for (size_t i = 0; i < bytes; ++i) {
    crc ^= header && i >= 16 && i < 20 ? 0 : data[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ (0xedb88320U & (0U - (crc & 1)));
  }
  return ~crc;
}

static bool rootEntryUsed (const uint8_t *entry)
{
  uint8_t used = 0;
  for (unsigned i = 0; i < 16; ++i) used |= entry[i];
  return used != 0;
}

// TB522FU uses a dedicated root partition. Validate both GPT copies before
// looking for SHNGROOT. The Android filesystem is never opened by this parser.
static bool mojitoGptName (const uint8_t *entry, const char *name)
{
  const size_t len = strnlen (name, 36);
  if (!len || len >= 36) return false;
  for (size_t i = 0; i < 36; ++i) {
    const uint8_t expected = i < len ? static_cast<uint8_t> (name[i]) : 0;
    if (entry[56 + i * 2] != expected || entry[57 + i * 2]) return false;
  }
  return true;
}

static bool mojitoCanonicalLabel (const uint8_t *entry)
{
  bool ended = false;
  if (!entry[56]) return false;
  for (unsigned i = 0; i < 36; ++i) {
    const uint8_t c = entry[56 + 2 * i];
    if (entry[57 + 2 * i]) return false;
    if (!c) ended = true;
    else if (ended || !((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) return false;
  }
  return ended;
}

// This diagnostic artifact is scoped to the equal-split 512 GB TB522FU only.
// Identical GPT copies cannot prove that a renamed Android partition is a
// macOS volume. Bind the roles and boundaries to the previously read layout.
static bool mojitoKnownLayout (const uint8_t *entries, uint32_t count)
{
  struct Role { uint32_t number; const char *name; uint64_t begin, end; };
  static constexpr Role roles[] = {
    { 9,  "super",       9864,     6039176 },
    { 12, "metadata",    6039208,  6055592 },
    { 15, "dataext_b",   6317736,  6448808 },
    { 16, "userdata",    6448808, 65160192 },
    { 17, "unixnu",     65160192,123871227 },
  };
  if (count < 17) return false;
  for (const Role &role : roles) {
    const uint8_t *e = entries + 128 * (role.number - 1);
    if (!rootEntryUsed (e) || !mojitoGptName (e, role.name) ||
        le64 (e + 32) != role.begin || le64 (e + 40) != role.end - 1) return false;
  }
  return true;
}

static bool findRootLayout (RootLayout *layout, const char **why, const char *wanted = "unixnu",
                            uint64_t lastLba = UINT32_MAX)
{
  gRootDiagnostic.stage = "GPT header";
  bzero (layout, sizeof (*layout));
  if (gRootLun != 0 || !wanted || strnlen (wanted, 7) != 6 || memcmp (wanted, "unixnu", 6)) {
    *why = "Mojito requires LUN 0 unixnu";
    return false;
  }
  if (!gScratch) {
    gScratch = static_cast<uint8_t *> (IOMallocData (kDataMax));
    if (!gScratch) {
      *why = "scratch alloc";
      return false;
    }
  }
  if (hostRead4k (gRootLun, 1, 1, gScratch) != kIOReturnSuccess) {
    *why = "GPT header read";
    return false;
  }
  if (le32 (gScratch) != 0x20494645U || le32 (gScratch + 4) != 0x54524150U || le32 (gScratch + 84) != 128) {
    *why = "GPT header";
    return false;
  }
  uint32_t headerBytes = le32 (gScratch + 12);
  if (le32 (gScratch + 8) != 0x00010000 || headerBytes < 92 || headerBytes > 4096 ||
      le32 (gScratch + 20) || le64 (gScratch + 24) != 1 ||
      rootCrc32 (gScratch, headerBytes, true) != le32 (gScratch + 16)) {
    *why = "GPT header CRC/revision";
    return false;
  }
  uint64_t backup = le64 (gScratch + 32), first = le64 (gScratch + 40), last = le64 (gScratch + 48);
  uint32_t entriesCrc = le32 (gScratch + 88);
  uint64_t entriesLba = le64 (gScratch + 72);
  uint32_t count = le32 (gScratch + 80);
  layout->gptHeaderCrc = le32 (gScratch + 16);
  layout->gptEntriesCrc = entriesCrc;
  layout->gptEntriesLba = entriesLba;
  layout->gptEntryCount = count;
  if (entriesLba < 2 || entriesLba > 64 || !count || count > 128) {
    *why = "GPT geometry";
    return false;
  }
  uint32_t blocks = (count * 128 + 4095) / 4096;
  // Validate the physical table locations *before* following either
  // array pointer. A CRC alone does not establish the correct address.
  if (backup != 123871231 || first != 6 || last != backup - 5 ||
      entriesLba != 2 || !rootEntryUsed (gScratch + 56)) {
    *why = "unrecognized Mojito LUN 0 geometry";
    return false;
  }
  // This path uses READ(10), so reject geometry beyond its actual LBA range.
  if (first < entriesLba + blocks || last < first || backup <= last || backup >= UINT32_MAX || backup != lastLba ||
      backup - last <= blocks) {
    *why = "GPT usable range";
    return false;
  }
  // Keep the primary header and table in the first half of the existing
  // allocation. Never read a backup pointer outside the reported capacity.
  static_assert (kDataMax >= 2 * 4 * 4096, "GPT mirror scratch");
  uint8_t *mirror = gScratch + 4 * 4096;
  gRootDiagnostic.stage = "GPT mirror header";
  if (headerBytes != 92 || hostRead4k (gRootLun, backup, 1, mirror) != kIOReturnSuccess ||
      memcmp (gScratch, mirror, 16) || le32 (mirror + 20) ||
      rootCrc32 (mirror, 92, true) != le32 (mirror + 16) ||
      le64 (mirror + 24) != backup || le64 (mirror + 32) != 1 ||
      memcmp (gScratch + 40, mirror + 40, 32) || memcmp (gScratch + 80, mirror + 80, 12)) {
    *why = "GPT mirror header mismatch";
    return false;
  }
  const uint64_t mirrorEntries = le64 (mirror + 72);
  if (mirrorEntries != backup - 4 || mirrorEntries <= last || mirrorEntries > backup - blocks) {
    *why = "GPT mirror array position";
    return false;
  }
  gRootDiagnostic.stage = "GPT entries";
  if (hostRead4k (gRootLun, entriesLba, blocks, gScratch) != kIOReturnSuccess) {
    *why = "GPT entries read";
    return false;
  }
  if (rootCrc32 (gScratch, count * 128) != entriesCrc) {
    *why = "GPT entries CRC";
    return false;
  }
  if (hostRead4k (gRootLun, mirrorEntries, blocks, mirror) != kIOReturnSuccess ||
      rootCrc32 (mirror, count * 128) != entriesCrc || memcmp (gScratch, mirror, count * 128)) {
    *why = "GPT mirror entries mismatch";
    return false;
  }
  bool found = false;
  uint32_t androidCount = 0;
  uint64_t androidLast = 0;
  for (uint32_t index = 0; index < count; index++) {
    const uint8_t *entry = gScratch + index * 128;
    if (!rootEntryUsed (entry)) continue;
    if (!rootEntryUsed (entry + 16) || !mojitoCanonicalLabel (entry)) {
      *why = "invalid GPT unique ID or label";
      return false;
    }
    uint64_t entryFirst = le64 (entry + 32), entryLast = le64 (entry + 40);
    if (entryFirst < first || entryLast < entryFirst || entryLast > last) {
      *why = "GPT partition bounds";
      return false;
    }
    for (uint32_t prior = 0; prior < index; ++prior) {
      const uint8_t *other = gScratch + prior * 128;
      if (rootEntryUsed (other) && (!memcmp (entry + 16, other + 16, 16) ||
          !memcmp (entry + 56, other + 56, 72))) {
        *why = "duplicate GPT unique ID or label";
        return false;
      }
      if (rootEntryUsed (other) && entryFirst <= le64 (other + 40) && le64 (other + 32) <= entryLast) {
        *why = "GPT partition overlap";
        return false;
      }
    }
    if (mojitoGptName (entry, "userdata")) {
      ++androidCount;
      androidLast = entryLast;
    }
    if (mojitoGptName (entry, wanted)) {
      if (found) {
        *why = "duplicate root partition";
        return false;
      }
      layout->userdataFirst = le64 (entry + 32);
      layout->userdataLast = le64 (entry + 40);
      found = true;
    }
  }
  if (!found || layout->userdataLast < layout->userdataFirst) {
    *why = "no selected root partition";
    return false;
  }
  if (androidCount != 1 || androidLast + 1 != layout->userdataFirst || !mojitoKnownLayout (gScratch, count)) {
    *why = "unexpected Mojito Android or unixnu partition geometry";
    return false;
  }
  gRootDiagnostic.first = layout->userdataFirst;
  gRootDiagnostic.last = layout->userdataLast;
  gRootDiagnostic.stage = "root manifest";
  // First block of the partition: manifest if the root image was flashed, ext4 otherwise.
  if (hostRead4k (gRootLun, layout->userdataFirst, 1, gScratch) != kIOReturnSuccess) {
    *why = "root partition first block read";
    return false;
  }
  layout->magic0 = le32 (gScratch);
  layout->magic1 = le32 (gScratch + 4);
  layout->ext4Magic = uint32_t (gScratch[1080]) | (uint32_t (gScratch[1081]) << 8);
  layout->ext4Blocks = le32 (gScratch + 1028);
  layout->manifestStatus = 1;
  if (layout->magic0 == 0x474e4853U && layout->magic1 == 0x544f4f52U) {        // "SHNGROOT"
    uint32_t version = le32 (gScratch + 8), n = le32 (gScratch + 12);
    uint64_t imageBytes = le64 (gScratch + 16);
    layout->manifestStatus = 2;
    // Version 1 holds windows only. Version 2 adds data objects (flags 3, 4096-byte blocks), which are read
    // by the kernel and never published as block devices; a version 1 parser refuses such a manifest.
    if ((version == 1 && n && n <= 4) || (version == 2 && n && n <= 8)) {
      SHA256_CTX context;
      uint8_t digest[32];
      SHA256_Init (&context);
      SHA256_Update (&context, gScratch, 4064);
      SHA256_Final (digest, &context);
      layout->manifestStatus = 3;
      if (memcmp (digest, gScratch + 4064, 32) == 0) {
        uint64_t partitionBytes = (layout->userdataLast - layout->userdataFirst + 1) * 4096ULL;
        layout->manifestStatus = 4;
        bool bounds = imageBytes >= 4096 && !(imageBytes & 4095) && imageBytes <= partitionBytes;
        for (uint32_t index = 0; index < n && bounds; index++) {
          const uint8_t *entry = gScratch + 24 + 128 * index;
          uint64_t offset = le64 (entry + 32), size = le64 (entry + 40);
          const bool isWindow = le32 (entry + 48) == 512 && le32 (entry + 52) == 1;
          const bool isObject = version == 2 && le32 (entry + 48) == 4096 && le32 (entry + 52) == 3;
          if ((offset & 4095) || offset < 4096 || (isWindow && (size & 511)) || !size || offset >= imageBytes ||
              size > imageBytes - offset || ((size + 4095) & ~4095ULL) > imageBytes - offset) {
            bounds = false;
            break;
          }
          if ((!isWindow && !isObject) || (isWindow && layout->windows == 4) || (isObject && layout->objects == 4)) {
            layout->manifestStatus = 7; bounds = false; break;
          }
          unsigned length = 0;
          while (length < 32 && entry[length] >= 0x20 && entry[length] <= 0x7e) ++length;
          if (!length || length == 32 || entry[length] != 0) {
            layout->manifestStatus = 5; bounds = false; break;
          }
          for (uint32_t prior = 0; prior < layout->windows + layout->objects; ++prior) {
            const RootWindow &other = prior < layout->windows ? layout->window[prior] : layout->object[prior - layout->windows];
            if (!strcmp (reinterpret_cast<const char *> (entry), other.name)) {
              layout->manifestStatus = 5; bounds = false; break;
            }
            // Include the final sector padding that a physical 4K read fetches.
            if (offset < other.offset + ((other.size + 4095) & ~4095ULL) &&
                other.offset < offset + ((size + 4095) & ~4095ULL)) {
              layout->manifestStatus = 6; bounds = false; break;
            }
          }
          if (!bounds) break;
          RootWindow &slot = isWindow ? layout->window[layout->windows++] : layout->object[layout->objects++];
          memcpy (slot.name, entry, 32);
          slot.name[31] = 0;
          slot.offset = offset;
          slot.size = size;
          memcpy (slot.sha256, entry + 56, 32);
        }
        if (bounds && !layout->windows) {
          layout->manifestStatus = 7;
          bounds = false;
        }
        if (bounds) {
          layout->imageBytes = imageBytes;
          layout->manifestStatus = 0;
        } else {
          layout->windows = layout->objects = 0;
        }
      }
    }
  }
  gRootDiagnostic.magic0 = layout->magic0;
  gRootDiagnostic.magic1 = layout->magic1;
  gRootDiagnostic.manifest = layout->manifestStatus;
  gRootDiagnostic.windows = layout->windows;
  return true;
}

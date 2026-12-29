// SPDX-License-Identifier: GPL-3.0-only
// The firmware's export table: every global symbol a .geapp may bind to,
// keyed by the 64-bit FNV-1a hash of its name and sorted by that hash.
//
// The table is a reserved, fixed-size array in the firmware image. After the
// firmware links, the build fills it from the linked ELF's own symbol table
// (home-exports.mjs, beside this file) before the ELF becomes the flashable
// image, so every address in it is exact. A firmware that was never filled has
// count 0 and loads no program.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace gea::platform::geapp {

inline constexpr char kExportsMagic[8] = {'G', 'E', 'A', 'X', 'P', 'O', 'R', 'T'};
inline constexpr std::uint32_t kExportsVersion = 1;

struct ExportsHeader {
	char magic[8];
	std::uint32_t version;
	std::uint32_t count;
	std::uint32_t capacity;
	std::uint32_t reserved;
};

struct ExportEntry {
	std::uint64_t hash;
	std::uint32_t address;
	// 32 bits of the export's signature digest (dwarf-abi.mjs): a variable's
	// type, a function's return and parameter types. 0: none recorded.
	std::uint32_t signature;
};

// The firmware's type layouts: a digest of every named type's layout (size,
// members, bases, virtual slots, enumerators), keyed by the FNV-1a hash of its
// qualified name and sorted by it. Filled after link like the export table.
inline constexpr char kLayoutsMagic[8] = {'G', 'E', 'A', 'L', 'A', 'Y', 'O', 'T'};

// Hash and digest as 32-bit words: 12 bytes an entry, 4-byte aligned.
struct LayoutEntry {
	std::uint32_t hashLow;
	std::uint32_t hashHigh;
	std::uint32_t digest;
};

constexpr std::uint64_t exportHash(const char *name)
{
	std::uint64_t hash = 0xcbf29ce484222325ull;
	for (; *name; ++name) {
		hash ^= static_cast<unsigned char>(*name);
		hash *= 0x100000001b3ull;
	}
	return hash;
}

// An export entry for a thread-local variable holds its offset in the
// firmware's TLS segment with this bit set (no firmware address has it).
inline constexpr std::uintptr_t kTlsExportTag = 0x80000000u;

// The firmware address of `name` (or, tagged kTlsExportTag, its TLS offset),
// or 0 when the firmware does not export it.
std::uintptr_t findExport(const char *name);
// The packager also uses this exported entry as the loader capability marker.
extern "C" std::uintptr_t geapp_find_export_id_v1(std::uint64_t id);
std::uint32_t exportCount();
std::uint32_t layoutCount();

// Whether a program's abi/<target> entry (what it was compiled against: type
// layouts and the signatures of its imports, cli/.../dwarf-abi.mjs
// programAbiEntry) fits this firmware. A layout or signature the firmware
// lacks is the program's own business (a type Home never uses, a symbol the
// loader reports when it binds); one the firmware has with another digest
// refuses the program, with `error` saying how many.
bool checkProgramAbi(const void *entry, std::size_t size, std::string &error);

}  // namespace gea::platform::geapp

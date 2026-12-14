#pragma once

#include "../arena.c"
#include "../base.h"
#include "../string8.h"
#include "../triangulate/earcut.h"
#include "types.h"
#include <assert.h>
#include <immintrin.h>
#include <raylib.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include <time.h>

// ------------------------  LIMITS  ------------------------
#define MVT_TEXTURE_SIZE (512 * 8)
#define MVT_MESH_SIZE (512 * 8)
#define LAYER_KEYS_MAX (1000)
#define LAYER_VALUES_MAX (1000)
#define LAYER_FEATURES_MAX (100000)

// ------------------------  STATIC DATA  ---------------------
static Arena vector_data_arena = {0};

typedef struct VT_VectorDataMap VT_VectorDataMap;
struct VT_VectorDataMap {
    VT_Coordinate key;
    VT_VectorData value;
};
static VT_VectorDataMap *vector_data_map = NULL;

// -----------------------  TYPES  ------------------------
typedef struct MVT_ProtobufData MVT_ProtobufData;
struct MVT_ProtobufData {
    U8 *v;
    U64 size;
};
DeclFixedArray(MVT_ProtobufDataArray, MVT_ProtobufData);

// implements the spec found here:
// https://github.com/mapbox/vector-tile-spec/tree/master/2.1
typedef enum GeometryType GeometryType;
enum GeometryType {
    GEOMETRY_TYPE_UNKNOWN = 0,
    GEOMETRY_TYPE_POINT = 1,
    GEOMETRY_TYPE_LINESTRING = 2,
    GEOMETRY_TYPE_POLYGON = 3,
};

typedef enum MVT_ProtobufLayerField MVT_ProtobufLayerField;
enum MVT_ProtobufLayerField {
    LAYER_FIELD_VERSION = 15,
    LAYER_FIELD_NAME = 1,
    LAYER_FIELD_FEATURES = 2,
    LAYER_FIELD_KEYS = 3,
    LAYER_FIELD_VALUES = 4,
    LAYER_FIELD_EXTENT = 5,
};

typedef enum MVT_ProtobufFeatureField MVT_ProtobufFeatureField;
enum MVT_ProtobufFeatureField {
    FEATURE_FIELD_ID = 1,
    FEATURE_FIELD_TAGS = 2,
    FEATURE_FIELD_TYPE = 3,
    FEATURE_FIELD_GEOMETRY = 4,
};

typedef enum WindingOrder WindingOrder;
enum WindingOrder {
    CLOCKWISE,
    COUNTER_CLOCKWISE,
};

typedef enum ProtobufValueType ProtobufValueType;
enum ProtobufValueType {
    VALUE_STRING = 1,
    VALUE_FLOAT = 2,
    VALUE_DOUBLE = 3,
    VALUE_INT = 4,
    VALUE_UINT = 5,
    VALUE_SINT = 6,
    VALUE_BOOL = 7,
};

typedef struct ProtobufValue ProtobufValue;
// TODO expand this list to all supported types
struct ProtobufValue {
    ProtobufValueType type;
    union {
        String8 string;
        float _float;
        double _double;
        S64 int64;
        S64 sint64;
        U64 uint64;
        bool _bool;
    } value;
};
DeclFixedArray(ProtobufValueArray, ProtobufValue);

typedef struct VT_TileGeometry VT_TileGeometry;
struct VT_TileGeometry {
    Coord2Array mesh_coords;    // holds the coordinates for every feature that gets
                                // transformed into a GPU mesh.
    Coord2Array texture_coords; // holds the coordinates for every feature that
                                // gets transformed into a GPU texture.
                                //
    // Definition taken from 4.3.4.4 Polygon Geometry Type.
    // A ring is a single closed path, a polygon is: exteriorRing (interiorRing)*
    // Multi polygons may have multiple polygons which in turn may consist of multiple rings
    SliceArray rings;            // holds range for every polygon-ring (NOT FEATURE!).
    SliceArray polygons;         // holds range for every (multi)-polygon
                                 // FEATURE! Indexes into polygon_coords.
    SliceArray polygon_features; // index into polygons and group them by features
    S64Array
        polygon_style_indices; // stores on style index per feature.
                               // INVARIANT: polygon_features.count = polygon_style_indices.count

    SliceArray line_strings;       // a slice into coords for every line-string.
    SliceArray multi_line_strings; // a slice into coords for every MULTI line-string.
                                   // if this only has one entry for a line string it is
                                   // a single line string. otherwise a multi line string
    S64Array multi_line_style_indices;

    SliceArray multi_points; // an index into coord for every (multi)-point.
    S64Array mutli_point_style_indices;
};

typedef enum MVT_PlotterCommand MVT_PlotterCommand;
enum MVT_PlotterCommand {
    MOVE_TO = 1,    // 2 parameters (dX, dY)
    LINE_TO = 2,    // 2 parameters (dX, dY)
    CLOSE_PATH = 7, // 0 parameters    -
};

typedef struct MVT_PlotterInstruction MVT_PlotterInstruction;
struct MVT_PlotterInstruction {
    U32 count;
    MVT_PlotterCommand command;
};

typedef struct MVT_Plotter MVT_Plotter;
struct MVT_Plotter {
    S32 pos_x, pos_y;
};

INTERNAL_FORCEINLINE static MVT_PlotterInstruction
InstructionFromCommandInteger(U32 command_integer) {
    return (MVT_PlotterInstruction){.command = command_integer & bitmask3,
                                    .count = command_integer >> 3};
}

INTERNAL_FORCEINLINE static S32 ParameterIntegerFromZigzagInteger(U32 zigzag_value) {
    return (S32)((zigzag_value >> 1) ^ (-(zigzag_value & 1)));
}

// reads a maximum of 5 bytes. Caller must ensure that we can read at least 8 bytes.
INTERNAL_FORCEINLINE static U32 U32FromVarInt128Branchless(MVT_ProtobufData data, U64 *ip) {
    //ASSERT(data.size >= *ip + 8, "Function requires overallocation to safely read 8 bytes from data[ip].");

    U64 bytes;
    memcpy(&bytes, &data.v[*ip], sizeof(bytes));

    // isolate the highest bit in every byte
    const U64 continuation_bits_mask = 0x8080808080808080UL;

    // lower 8 bits contain the set continuation bits
    const U64 set_contiuation_bits = _pext_u64(bytes, continuation_bits_mask);

    // this is the size of our varint
    const U64 varint_size = __tzcnt_u64(~set_contiuation_bits) + 1L;

    // extract data bits
    const U64 data_bits = _pext_u64(bytes, ~continuation_bits_mask);
    *ip += varint_size;

    // zero all bits that do not belong to this varint
    const U32 decoded_val = (U32)_bzhi_u64(data_bits, varint_size * 7UL);
    return decoded_val;
}

static U64 DecodeVarInt128(const MVT_ProtobufData data, U32 allowed_bytes_read, U64 *ip) {
    U64 result = 0;
    S32 shift = 0;
    for (U32 i = 0; i < allowed_bytes_read; i += 1, shift += 7) {
        result |= (U64)(data.v[i + *ip] & bitmask7) << shift;
        if ((data.v[i + *ip] & bit8) != bit8) {
            *ip += i + 1;
            return result;
        }
    }
    ERROR_MSG("invalid VarInt128 detected");
}

static U64 DecodeVarInt128Branchless(const MVT_ProtobufData data, U64 *ip) {
    U64 lower_8_bytes;
    U64 upper_2_bytes = 0;
    memcpy(&lower_8_bytes, &data.v[*ip], sizeof(lower_8_bytes));
    memcpy(&upper_2_bytes, &data.v[*ip + sizeof(lower_8_bytes)], 2);

    // isolate the highest bit in every byte
    const U64 continuation_bits_mask = 0x8080808080808080UL;

    // lower 8 bits contain the set continuation bits
    const U64 set_contiuation_bits = _pext_u64(lower_8_bytes, continuation_bits_mask);

    const U64 lower_continuation_bits_count = __tzcnt_u64(~set_contiuation_bits);

    const U64 nineth_byte_is_continuation = ((upper_2_bytes & 0x80UL) >> 7UL) & (lower_continuation_bits_count == 8UL);

    // this is the size of our varint
    const U64 varint_size = lower_continuation_bits_count + 1L + nineth_byte_is_continuation;

    // create the pext mask but only pext the lower "size" bytes.
    const U64 decoded_lower_8_bytes = _pext_u64(lower_8_bytes, ~continuation_bits_mask);

    const U64 decoded_upper_2_bytes = _pext_u64(upper_2_bytes, ~continuation_bits_mask) << 56UL;
    *ip += varint_size;
    return _bzhi_u64(decoded_lower_8_bytes + decoded_upper_2_bytes, varint_size * 7UL);
}

static S64 DecodeVarInt128Signed(const MVT_ProtobufData data, U32 allowed_bytes_read, U64 *ip) {
    U64 val = 0;
    S32 shift = 0;
    U32 i = 0;
    U64 c;
    do {
        c = data.v[*ip + i];
        val |= (c & 0x7f) << shift;
        i += 1;
        shift += 7;
    } while (c & 0x80 && i < allowed_bytes_read);
    if (shift < 64 && c & 0x40) {
        val |= ~0ULL << shift;
    }
    *ip += i;
    return (S64)val;
}

INTERNAL_FORCEINLINE static S64 S64FromVarInt128(MVT_ProtobufData data, U64 *ip) {
    return DecodeVarInt128Signed(data, 10, ip);
}

INTERNAL_FORCEINLINE static U64 U64FromVarInt128(MVT_ProtobufData data, U64 *ip) {
    //return DecodeVarInt128(data, 10, ip);
    return DecodeVarInt128Branchless(data, ip);
}

INTERNAL_FORCEINLINE static U32 U32FromVarInt128(MVT_ProtobufData data, U64 *ip) {
    //return safe_cast_u32(DecodeVarInt128(data, 5, ip));
    return U32FromVarInt128Branchless(data, ip);
}

// INTERNAL_FORCEINLINE static U32 U32FromVarInt128(MVT_ProtobufData data, U64 *ip) {
//     const U64 saved_ip = *ip;
//     const U64 original_ip = saved_ip;
//     const U32 orig = safe_cast_u32(DecodeVarInt128(data, 5, &original_ip));
//     const U32 new = U32FromVarInt128Branchless(data, &saved_ip);
//     ASSERT(orig == new, "Decoding mismatch, expected: %d, got: %d", orig, new);
//     ASSERT(original_ip == saved_ip, "Decoding mismatch ips do not match");
//     *ip = original_ip;
// }

INTERNAL_FORCEINLINE static MVT_PlotterInstruction
PlotterInstructionFromProtobufData(MVT_ProtobufData data, U64 *ip) {
    const U32 command_integer = U32FromVarInt128(data, ip);
    return InstructionFromCommandInteger(command_integer);
}

// see "Message Structure" in https://protobuf.dev/programming-guides/encoding
// the protobuf value is a 32bit value that stores (field_number << 3) | wire_type
typedef struct ProtobufTag ProtobufTag;
struct ProtobufTag {
    U32 field_number;
    enum { VARINT = 0, I64 = 1, LEN = 2, SGROUP = 3, EGROUP = 4, I32 = 5 } wire_type;
};

INTERNAL_FORCEINLINE static ProtobufTag TagFromProtobufData(MVT_ProtobufData data, U64 *ip) {
    const U32 raw_bytes = U32FromVarInt128(data, ip);
    return (ProtobufTag){.field_number = raw_bytes >> 3, .wire_type = raw_bytes & bitmask3};
}

INTERNAL_FORCEINLINE static String8 String8FromProtobufData(MVT_ProtobufData data, U64 *ip) {
    const U32 string_size = U32FromVarInt128(data, ip);
    const char *string_start = (const char *)data.v + *ip;
    *ip += string_size;
    return (String8){string_start, string_size};
}

INTERNAL_FORCEINLINE static F64 F64FromProtobufData(MVT_ProtobufData data, U64 *ip) {
    F64 val;
    const U8 *src = data.v + *ip;
    memcpy(&val, src, sizeof(F64));
    *ip += sizeof(F64);
    return val;
}

INTERNAL_FORCEINLINE static F32 F32FromProtobufData(MVT_ProtobufData data, U64 *ip) {
    F32 val;
    const U8 *src = data.v + *ip;
    memcpy(&val, src, sizeof(F32));
    *ip += sizeof(F32);
    return val;
}

INTERNAL_FORCEINLINE static S64 S64FromProtobufData(MVT_ProtobufData data, U64 *ip) {
    S64 val;
    const U8 *src = data.v + *ip;
    memcpy(&val, src, sizeof(S64));
    *ip += sizeof(S64);
    return val;
}

INTERNAL_FORCEINLINE static S32 S32FromProtobufData(MVT_ProtobufData data, U64 *ip) {
    S32 val;
    const U8 *src = data.v + *ip;
    memcpy(&val, src, sizeof(S32));
    *ip += sizeof(S32);
    return val;
}

INTERNAL_FORCEINLINE static U32 U32FromProtobufData(MVT_ProtobufData data, U64 *ip) {
    U32 val;
    const U8 *src = data.v + *ip;
    memcpy(&val, src, sizeof(U32));
    *ip += sizeof(U32);
    return val;
}

INTERNAL_FORCEINLINE static U64 U64FromProtobufData(MVT_ProtobufData data, U64 *ip) {
    U64 val;
    const U8 *src = data.v + *ip;
    memcpy(&val, src, sizeof(U64));
    *ip += sizeof(U64);
    return val;
}

static S32 LayerCount(const MVT_ProtobufData data) {
    U64 ip = 0;
    S32 count = 0;
    while (ip < data.size) {
        const ProtobufTag tag = TagFromProtobufData(data, &ip);
        assert(tag.wire_type == LEN);
        assert(tag.field_number == 3);
        const U32 layer_length = U32FromVarInt128(data, &ip);
        ip += layer_length;
        assert(layer_length > 0);
        count += 1;
    }
    assert(ip == data.size);
    return count;
}

static ProtobufValue ProtobufParseValue(MVT_ProtobufData data, U64 *ip) {
    ProtobufValue val = {0};
    const ProtobufTag tag = TagFromProtobufData(data, ip);
    val.type = tag.field_number;
    switch (val.type) {
    case VALUE_STRING: {
        val.value.string = String8FromProtobufData(data, ip);
    } break;
    case VALUE_FLOAT: {
        val.value._float = F32FromProtobufData(data, ip);
    } break;
    case VALUE_DOUBLE: {
        val.value._double = F64FromProtobufData(data, ip);
    } break;
    case VALUE_INT: {
        val.value.int64 = S64FromVarInt128(data, ip);
    } break;
    case VALUE_UINT: {
        val.value.uint64 = U64FromVarInt128(data, ip);
    } break;
    case VALUE_SINT: {
        const U64 zigzag_value = U64FromVarInt128(data, ip);
        val.value.sint64 = (S64)((zigzag_value >> 1) ^ (-(zigzag_value & 1)));
    } break;
    case VALUE_BOOL: {
        val.value._bool = U64FromVarInt128(data, ip);
    } break;
    default:
        ERROR_MSG("invalid Protbuf value");
    }
    return val;
}

// Parse a paramter integer. See spec at 4.3.2.
INTERNAL_FORCEINLINE static S32 ParameterFromProtobufData(const MVT_ProtobufData data, U64 *ip) {
    return ParameterIntegerFromZigzagInteger(U32FromVarInt128(data, ip));
}

// Determine the winding order of a polygon by searching for the bottom right vertex and then
// performing the cross product including the neighbors this vertex has.
static WindingOrder WindingOrderFromCoords(Coord2Slice coords) {
    Coord2 coord_min = (Coord2){.x = min_F64, .y = max_F64};
    S32 index_min = 0;
    for (S32 i = 0; i < coords.count; i += 1) {
        Coord2 c = coords.v[i];
        if (c.y < coord_min.y || (c.y == coord_min.y && c.x > coord_min.x)) {
            index_min = i;
            coord_min = c;
        }
    }
    const Coord2 a = coords.v[index_min];
    const Coord2 b = coords.v[(index_min + coords.count - 1) % coords.count];
    const Coord2 c = coords.v[(index_min + 1) % coords.count];
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x) > 0.f ? CLOCKWISE
                                                                       : COUNTER_CLOCKWISE;
}

// Read 2 Parameter Integers (4.3.2) and advance the plotter creating a point
static void PlotterReadParametersAndCreatePoint(MVT_ProtobufData data, U64 *ip,
                                                MVT_Plotter *plotter, Coord2Array *coords,
                                                F64 scale_factor) {
    plotter->pos_x += ParameterFromProtobufData(data, ip);
    plotter->pos_y += ParameterFromProtobufData(data, ip);
    Coord2ArrayPush(
        coords, (Coord2){.x = plotter->pos_x * scale_factor, .y = plotter->pos_y * scale_factor});
}

// Parse Polygon Coords. Specified at 4.3.4.4. Polygon Geometry Type.
// A polygon MUST consist of an exterior ring and zero or more interior rings.
static void MultiPolygonFromProtobufData(VT_TileGeometry *tile_geometry,
                                         const MVT_ProtobufData data, const Slice geometry,
                                         const S64 style_index, const F64 scale_factor) {

    MVT_Plotter plotter = {0};
    S32 polygon_ring_start = tile_geometry->rings.count;
    S32 polygon_vertex_start = tile_geometry->mesh_coords.count;
    S32 feature_start = tile_geometry->polygons.count;
    for (U64 ip = (U64)geometry.min; ip < ((U64)geometry.min + (U64)geometry.count);) {
        const MVT_PlotterInstruction instruction = PlotterInstructionFromProtobufData(data, &ip);
        switch (instruction.command) {
        case MOVE_TO: {
            assert(instruction.count == 1);
            PlotterReadParametersAndCreatePoint(data, &ip, &plotter, &tile_geometry->mesh_coords,
                                                scale_factor);
        } break;
        case LINE_TO: {
            assert(instruction.count > 1);
            for (U32 i = 0; i < instruction.count; i += 1) {
                PlotterReadParametersAndCreatePoint(data, &ip, &plotter,
                                                    &tile_geometry->mesh_coords, scale_factor);
            }
        } break;
        case CLOSE_PATH: {
            // if we encounter a COUNTER_CLOCKWISE (exterior) ring and have encountered a ring
            // already, append the previous polygon to the polygon list.
            assert(instruction.count == 1);
            const WindingOrder winding = WindingOrderFromCoords(
                Coord2SliceFromArrayStart(&tile_geometry->mesh_coords, polygon_vertex_start));
            switch (winding) {
            case COUNTER_CLOCKWISE: {
                if (tile_geometry->rings.count > polygon_ring_start) {
                    SliceArrayPush(
                        &tile_geometry->polygons,
                        (Slice){.min = polygon_ring_start,
                                .count = tile_geometry->rings.count - polygon_ring_start});
                    polygon_ring_start = tile_geometry->rings.count;
                }
            } break;
            case CLOCKWISE:
                break;
            }
            SliceArrayPush(&tile_geometry->rings,
                           (Slice){polygon_vertex_start,
                                   tile_geometry->mesh_coords.count - polygon_vertex_start});
            polygon_vertex_start = tile_geometry->mesh_coords.count;
        } break;
        }
    }
    SliceArrayPush(&tile_geometry->polygons,
                   (Slice){.min = polygon_ring_start,
                           .count = tile_geometry->rings.count - polygon_ring_start});

    // add an entry to the feature list with the range and the corresponding style
    SliceArrayPush(
        &tile_geometry->polygon_features,
        (Slice){.min = feature_start, .count = tile_geometry->polygons.count - feature_start});
    S64ArrayPush(&tile_geometry->polygon_style_indices, style_index);
}

static void MultiLineStringFromProtobufData(VT_TileGeometry *tile_geometry,
                                            const MVT_ProtobufData data, const Slice geometry,
                                            const S64 style_index, const F64 scale_factor) {
    assert(geometry.min >= 0);
    assert(geometry.count >= 1);
    MVT_Plotter plotter = {0};
    S32 line_string_start = tile_geometry->texture_coords.count;
    const S32 multi_line_string_start = tile_geometry->line_strings.count;
    bool encountered_move_to = false;
    for (U64 ip = (U64)geometry.min; ip < ((U64)geometry.min + (U64)geometry.count);) {
        const MVT_PlotterInstruction instruction = PlotterInstructionFromProtobufData(data, &ip);
        switch (instruction.command) {
        case MOVE_TO: {
            if (encountered_move_to) {
                const S32 line_string_coordinate_count =
                    tile_geometry->texture_coords.count - line_string_start;
                assert(line_string_coordinate_count > 0);
                SliceArrayPush(
                    &tile_geometry->line_strings,
                    (Slice){.min = line_string_start, .count = line_string_coordinate_count});
                line_string_start = tile_geometry->texture_coords.count;
            }
            assert(instruction.count == 1);
            PlotterReadParametersAndCreatePoint(data, &ip, &plotter, &tile_geometry->texture_coords,
                                                scale_factor);
            encountered_move_to = true;
        } break;
        case LINE_TO: {
            assert(instruction.count > 0);
            for (U32 i = 0; i < instruction.count; i += 1) {
                PlotterReadParametersAndCreatePoint(data, &ip, &plotter,
                                                    &tile_geometry->texture_coords, scale_factor);
            }
        } break;
        case CLOSE_PATH: {
            ERROR_MSG("invalid command CLOSE_PATH for LINESTRING");
        } break;
        }
    }
    const S32 line_string_coordinate_count =
        tile_geometry->texture_coords.count - line_string_start;
    assert(line_string_coordinate_count > 0);
    SliceArrayPush(&tile_geometry->line_strings,
                   (Slice){.min = line_string_start, .count = line_string_coordinate_count});
    SliceArrayPush(&tile_geometry->multi_line_strings,
                   (Slice){.min = multi_line_string_start,
                           .count = tile_geometry->line_strings.count - multi_line_string_start});
    S64ArrayPush(&tile_geometry->multi_line_style_indices, style_index);
    assert(tile_geometry->multi_line_strings.count ==
           tile_geometry->multi_line_style_indices.count);
}

static void PointFromProtobufData(VT_TileGeometry *tile_geometry, const MVT_ProtobufData data,
                                  const Slice geometry, const S64 style_index, F64 scale_factor) {
    assert(geometry.min >= 0);
    assert(geometry.count >= 1);
    MVT_Plotter plotter = {0};
    const S32 point_start = tile_geometry->texture_coords.count;
    for (U64 ip = (U64)geometry.min; ip < ((U64)geometry.min + (U64)geometry.count);) {
        const MVT_PlotterInstruction instruction = PlotterInstructionFromProtobufData(data, &ip);
        switch (instruction.command) {
        case MOVE_TO: {
            assert(instruction.count > 0);
            for (U32 i = 0; i < instruction.count; i += 1) {
                PlotterReadParametersAndCreatePoint(data, &ip, &plotter,
                                                    &tile_geometry->texture_coords, scale_factor);
            }
        } break;
        case LINE_TO: {
            ERROR_MSG("invalid command LINE_TO for POINT");
        } break;
        case CLOSE_PATH: {
            ERROR_MSG("invalid command CLOSE_PATH for POINT");
        } break;
        }
    }
    SliceArrayPush(&tile_geometry->multi_points,
                   (Slice){point_start, tile_geometry->texture_coords.count - point_start});
    S64ArrayPush(&tile_geometry->mutli_point_style_indices, style_index);
    assert(tile_geometry->multi_points.count == tile_geometry->mutli_point_style_indices.count);
}

// returns the index of the style. -1 if not found.
static S64 ValueFromLayerKeyFilter(VT_StyleMap *map, String8 layer_name, String8 filter_key,
                                   S64 filter_value, S32 zoom, GeometryType geometry_type) {
    VT_StyleMapKey key = (VT_StyleMapKey){0};
    key.layer_hash = HashFromString8(0, layer_name);
    key.filter_key_hash = HashFromString8(0, filter_key);
    key.filter_value = filter_value;
    key.zoom = zoom;
    switch (geometry_type) {
    case GEOMETRY_TYPE_UNKNOWN:
        ERROR_MSG("invalid geometry type when acccessing style information\n");
    case GEOMETRY_TYPE_POINT: {
        key.paint_type = CIRCLE;
    } break;
    case GEOMETRY_TYPE_LINESTRING: {
        key.paint_type = LINE;
    } break;
    case GEOMETRY_TYPE_POLYGON: {
        key.paint_type = FILL;
    } break;
    }
    S64 index = hmgeti(map, key);
    if (index == -1) {
        key.paint_type = SYMBOL;
        index = hmgeti(map, key);
    }
    return index;
}

// parses Features and writes the coords into the provided layercoords for triangulation ->
// mesh/texture generation
static void FeaturesFromProtobuf(VT_TileGeometry *tile_geometry, MVT_ProtobufDataSlice features,
                                 String8 layer_name, String8Slice keys, ProtobufValueSlice values,
                                 VT_Coordinate tile_coordinate, VT_StyleMap *style_map,
                                 F64 scale_factor) {
    for (S32 i = 0; i < features.count; i += 1) {
        MVT_ProtobufData feature = features.v[i];

        GeometryType geometry_type = GEOMETRY_TYPE_UNKNOWN;

        // assume there may be no filter key-value pairs, therefore set the initial value to
        // a lookup of layer_name and zoom.
        VT_StyleMapKey key = {0};
        key.layer_hash = HashFromString8(0, layer_name);
        key.zoom = (U32)tile_coordinate.level;
        S64 feature_style_index = hmgeti(style_map, key);

        Slice geometry_slice = {0};
        Range tags_range = {0};
        S32 feature_field_tags_count = 0; // ensure that the tags field only appears once
        U64 ip = 0;
        while (ip < feature.size) {
            const U64 saved_ip = ip;
            const ProtobufTag feature_field = TagFromProtobufData(feature, &ip);
            switch (feature_field.field_number) {
            case FEATURE_FIELD_ID: {
                // ID: skip (is optional anyway)
                assert(feature_field.wire_type == VARINT);
                const U64 id = U64FromVarInt128(feature, &ip);
                (void)id;
            } break;
            case FEATURE_FIELD_TAGS: {
                // TAGS:
                assert(feature_field.wire_type == LEN);
                const U32 tags_size = U32FromVarInt128(feature, &ip);
                tags_range = (Range){.min = safe_cast_s32_from_u64(ip),
                                     .max = safe_cast_s32_from_u64(ip + tags_size)};
                ip += tags_size;
                feature_field_tags_count += 1;
                assert(feature_field_tags_count < 2);
            } break;
            case FEATURE_FIELD_TYPE: {
                assert(feature_field.wire_type == VARINT);
                geometry_type = U32FromVarInt128(feature, &ip);
            } break;
            case FEATURE_FIELD_GEOMETRY: {
                assert(feature_field.wire_type == LEN);
                const U32 geometry_size = U32FromVarInt128(feature, &ip);
                geometry_slice = (Slice){.min = safe_cast_s32_from_u64(ip),
                                         .count = safe_cast_s32_from_u32(geometry_size)};
                ip += geometry_size;
            } break;
            default:
                ERROR_MSG("invalid field number for feature: %d", feature_field.field_number);
            }
            assert(saved_ip < ip); // ensure we are making progress
        }

        // The tags are layed out as (key: VarInt128, val: VarInt128)*
        // Look up the style for this feature by iterating over the key-value
        // pairs for this feature and take the last (?) one that fits.
        // This requires writing to the Texture/Mesh here as we have the correct style
        // info for this feature.
        assert(geometry_type != GEOMETRY_TYPE_UNKNOWN);
        feature_style_index = ValueFromLayerKeyFilter(style_map, layer_name, (String8){0}, 0,
                                                      tile_coordinate.level, geometry_type);
        for (U64 j = (U64)tags_range.min; j < (U64)tags_range.max;) {
            const U32 tag_key_index = U32FromVarInt128(feature, &j);
            const U32 tag_value_index = U32FromVarInt128(feature, &j);
            assert(tag_key_index < (U32)keys.count);
            assert(tag_value_index < (U32)values.count);
            const String8 tag_key = keys.v[tag_key_index];
            const ProtobufValue tag_value = values.v[tag_value_index];
            if (tag_value.type == VALUE_SINT) {
                S64 style_index =
                    ValueFromLayerKeyFilter(style_map, layer_name, tag_key, tag_value.value.sint64,
                                            tile_coordinate.level, geometry_type);
                if (style_index != -1) {
                    feature_style_index = style_index;
                }
            }
        }

        // for now ensure we have found each style
        if (feature_style_index == -1) {
            DEBUG_MSG("[WARINIG] no style for feature in (r: %d, c: %d, l: %d) - %.*s\n",
                      tile_coordinate.row, tile_coordinate.col, tile_coordinate.level,
                      (int)layer_name.len, layer_name.buf)
            continue;
        }
        assert(feature_style_index != -1);
        assert(feature_style_index < hmlen(style_map));

        switch (geometry_type) {
        case GEOMETRY_TYPE_UNKNOWN: {
            ERROR_MSG("UNKNOWN geometry not supported")
        } break;
        case GEOMETRY_TYPE_POINT: {
            assert(style_map[feature_style_index].value.type == CIRCLE ||
                   style_map[feature_style_index].value.type == SYMBOL);
            PointFromProtobufData(tile_geometry, feature, geometry_slice, feature_style_index,
                                  scale_factor);
        } break;
        case GEOMETRY_TYPE_LINESTRING: {
            // note symbols can also be used on lines, see:
            // https://docs.mapbox.com/style-spec/reference/layers/#layout-symbol-symbol-placement
            assert(style_map[feature_style_index].value.type == LINE ||
                   style_map[feature_style_index].value.type == SYMBOL);
            MultiLineStringFromProtobufData(tile_geometry, feature, geometry_slice,
                                            feature_style_index, scale_factor);
        } break;
        case GEOMETRY_TYPE_POLYGON: {
            // note symbols can also be used on polygons, see:
            // https://docs.mapbox.com/style-spec/reference/layers/#layout-symbol-symbol-placement
            assert(style_map[feature_style_index].value.type == FILL ||
                   style_map[feature_style_index].value.type == SYMBOL);
            MultiPolygonFromProtobufData(tile_geometry, feature, geometry_slice,
                                         feature_style_index, scale_factor);
        } break;
        }
    }
}

// Draw all vector data to the specified render texture.
// The corresponding styles are taken from the styles map provided.
static void TileTextureFromVectorData(const VT_VectorData *data, VT_StyleMap *styles,
                                      VT_SpriteInfo sprite_info,
                                      const RenderTexture2D *target_texture) {
    // TODO: apply styling
    BeginTextureMode(*target_texture);
    ClearBackground(BLANK);
    for (S32 i = 0; i < data->multi_points.count; i += 1) {
        const Slice multi_point = data->multi_points.v[i];
        const S64 point_style_index = data->mutli_point_style_indices.v[i];
        assert(point_style_index != -1);
        assert(point_style_index < hmlen(styles));
        const VT_StyleMapValue point_style = styles[point_style_index].value;
        assert(point_style.type == SYMBOL || point_style.type == CIRCLE);
        for (S32 j = multi_point.min; j < multi_point.count; j += 1) {
            const Vector2 point = Vector2FromCoord2(data->texture_coords.v[j]);
            switch (point_style.type) {
            case SYMBOL: {
                const S64 icon_image_index =
                    hmgeti(sprite_info.positions, point_style.paint.icon_image);
                if (icon_image_index == -1) {
                    // TODO: what do we do if we do not have the icon?
                    continue;
                }
                assert(icon_image_index != -1);
                const VT_SpriteValue sprite_pos = sprite_info.positions[icon_image_index].value;

                DrawTextureRec(sprite_info.texture,
                               (Rectangle){(F32)sprite_pos.x, (F32)sprite_pos.y,
                                           (F32)sprite_pos.width, (F32)sprite_pos.height},
                               point, WHITE);
            } break;
            case CIRCLE: {
                DrawCircleV(point, 15.f, point_style.paint.circle_color);
            } break;
            case FILL:
            case LINE:
                ERROR_MSG("unreachable");
            }
        }
    }
    for (S32 mls_index = 0; mls_index < data->multi_line_strings.count; mls_index += 1) {
        const Slice multi_line_string = data->multi_line_strings.v[mls_index];
        const S64 line_style_index = data->multi_line_style_indices.v[mls_index];
        assert(line_style_index != -1);
        assert(line_style_index < hmlen(styles));
        const VT_StyleMapValue line_style = styles[line_style_index].value;
        switch (line_style.type) {
        case LINE: {
            for (S32 ls_index = multi_line_string.min;
                 ls_index < multi_line_string.min + multi_line_string.count; ls_index += 1) {
                const Slice line_string = data->line_strings.v[ls_index];
                for (S32 k = line_string.min; k < line_string.min + line_string.count - 1; k += 1) {
                    const Vector2 a = Vector2FromCoord2(data->texture_coords.v[k]);
                    const Vector2 b = Vector2FromCoord2(data->texture_coords.v[k + 1]);
                    DrawLineEx(a, b, 5.f, line_style.paint.line_color);
                }
            }
        } break;
        case SYMBOL: {
            // TODO: not implemented, see
            // https://docs.mapbox.com/style-spec/reference/layers/#layout-symbol-symbol-placement
        } break;
        case FILL:
        case CIRCLE:
            ERROR_MSG("invalid style type for line")
        }
    }
    EndTextureMode();
}

// creates a mesh from the relevant coords and polygon
// stores the mesh triangle soup on the vector_data_arena and updates the reference in
// dst_vector_data.
static Mesh MeshFromPolygonGeometry(VT_VectorData *dst_vector_data,
                                    const VT_TileGeometry *src_geometry,
                                    const VT_StyleMap *style_map) {
    // TODO: handle if no mesh geometry is present in this tile
    Temp_Arena_Memory scratch = GetScratch();

    // account for some triangulation that might violate #triangulated triangles = #coords - 2.
    TriangleArray triangles = TriangleArrayNew(scratch.arena, src_geometry->mesh_coords.count * 2);
    // store the Range each feature occupies in the triangle array.
    // This means each feature has the same index here as in src_geometry->polygon_style_indices
    RangeArray triangulated_features =
        RangeArrayNew(scratch.arena, src_geometry->mesh_coords.count * 2);
    S32Array contour_sizes = S32ArrayNew(scratch.arena, src_geometry->rings.count);

    for (S32 feat = 0; feat < src_geometry->polygon_features.count; feat += 1) {
        const S32 triangle_min = triangles.count;
        const Range feature = RangeFromSlice(src_geometry->polygon_features.d[feat]);

        for (S32 i = feature.min; i < feature.max; i += 1) {
            const Slice polygon_contours = src_geometry->polygons.d[i];
            const S32 start_index = src_geometry->rings.d[polygon_contours.min].min;
            const S32 triangle_index_first = triangles.count;
            S32 polygon_vertex_count = 0;
            for (S32 j = polygon_contours.min; j < polygon_contours.min + polygon_contours.count;
                 j += 1) {
                const S32 contour_vertex_count = src_geometry->rings.d[j].count;
                S32ArrayPush(&contour_sizes, contour_vertex_count);
                polygon_vertex_count += contour_vertex_count;
            }
            Earcut(&triangles,
                   Coord2SliceFromArrayExt(&src_geometry->mesh_coords, start_index,
                                           polygon_vertex_count),
                   S32SliceFromArray(&contour_sizes));
            // we need to fix the indices as they are local to a polygon, but they
            // now point into the global coordinate array.
            for (S32 j = triangle_index_first; j < triangles.count; j += 1) {
                Triangle *triangle = &triangles.d[j];
                triangle->a += start_index;
                triangle->b += start_index;
                triangle->c += start_index;
                assert(triangle->a >= start_index);
                assert(triangle->a < src_geometry->mesh_coords.count);
                assert(triangle->b >= start_index);
                assert(triangle->b < src_geometry->mesh_coords.count);
                assert(triangle->c >= start_index);
                assert(triangle->c < src_geometry->mesh_coords.count);
            }
            S32ArrayReset(&contour_sizes);
        }
        RangeArrayPush(&triangulated_features,
                       (Range){.min = triangle_min, .max = triangles.count});
    }

    // create a big mesh (triangle soup) to avoid unsigned short limit for
    // indicdes in openGL.
    // Furthermore we need to set the color for each vertex.
    assert(triangles.count > 0);
    const S32 vertex_soup_count = triangles.count * 3;
    const Mesh mesh = (Mesh){
        // x, y, z coords per vertex
        .vertices = arena_alloc_array(&vector_data_arena, float, vertex_soup_count * 3),
        .vertexCount = vertex_soup_count,
        .triangleCount = triangles.count,
        // RGBA = 4 bytes per color
        .colors = arena_alloc_array(&vector_data_arena, unsigned char, vertex_soup_count * 4)};
    dst_vector_data->vertex_count = vertex_soup_count;
    dst_vector_data->vertex_soup = mesh.vertices;
    dst_vector_data->triangle_count = mesh.triangleCount;
    dst_vector_data->triangle_colors = mesh.colors;

    // vertex and color pointers
    S32 v = 0;
    S32 c = 0;
    for (S32 feat = 0; feat < triangulated_features.count; feat += 1) {
        const Range feature = triangulated_features.d[feat];
        const VT_StyleMapValue style = style_map[src_geometry->polygon_style_indices.d[feat]].value;
        assert(style.type == FILL);
        const Color triangle_color = style.paint.fill_color;

        for (S32 triangle_idx = feature.min; triangle_idx < feature.max; triangle_idx += 1) {
            const Triangle t = triangles.d[triangle_idx];
            mesh.vertices[v++] = (float)src_geometry->mesh_coords.d[t.a].x;
            mesh.vertices[v++] = (float)src_geometry->mesh_coords.d[t.a].y + 512;
            mesh.vertices[v++] = 0.f;
            mesh.vertices[v++] = (float)src_geometry->mesh_coords.d[t.c].x;
            mesh.vertices[v++] = (float)src_geometry->mesh_coords.d[t.c].y + 512;
            mesh.vertices[v++] = 0.f;
            mesh.vertices[v++] = (float)src_geometry->mesh_coords.d[t.b].x;
            mesh.vertices[v++] = (float)src_geometry->mesh_coords.d[t.b].y + 512;
            mesh.vertices[v++] = 0.f;

            // set color for each of the 3 vertices
            for (S32 i = 0; i < 3; i += 1) {
                mesh.colors[c++] = triangle_color.r;
                mesh.colors[c++] = triangle_color.g;
                mesh.colors[c++] = triangle_color.b;
                mesh.colors[c++] = triangle_color.a;
            }
        }
    }

    assert(mesh.vertexCount > 2);
    assert(mesh.triangleCount > 0);
    // check that we have colored all vertices
    assert(c % 4 == 0);
    assert(v % 3 == 0);
    assert(c / 4 == v / 3);
    temp_arena_memory_end(scratch);
    return mesh;
}

static Mesh MeshFromVectorData(const VT_VectorData *vector_data) {
    return (Mesh){
        // x, y, z coords per vertex
        .vertices = vector_data->vertex_soup,
        .vertexCount = vector_data->vertex_count,
        .triangleCount = vector_data->triangle_count,
        // RGBA = 4 bytes per color
        .colors = vector_data->triangle_colors,
    };
}

// creates a new tile with very conservative size estimates
static VT_TileGeometry *CreateNewTile(Arena *arena, S32 tile_size) {
    VT_TileGeometry *tile = arena_alloc(arena, sizeof(VT_TileGeometry));
    tile->mesh_coords = Coord2ArrayNew(arena, tile_size);
    tile->texture_coords = Coord2ArrayNew(arena, tile_size);

    tile->rings = SliceArrayNew(arena, tile_size);
    tile->polygons = SliceArrayNew(arena, tile_size);
    tile->polygon_features = SliceArrayNew(arena, tile_size);
    tile->polygon_style_indices = S64ArrayNew(arena, tile_size);

    tile->line_strings = SliceArrayNew(arena, tile_size);
    tile->multi_line_strings = SliceArrayNew(arena, tile_size);
    tile->multi_line_style_indices = S64ArrayNew(arena, tile_size);

    tile->multi_points = SliceArrayNew(arena, tile_size);
    tile->mutli_point_style_indices = S64ArrayNew(arena, tile_size);
    return tile;
}

// parse a MVT and store it as a mesh/texture on the local cache.
// It computes the following:
// - 1 Texture
// - 1 Mesh
// - caches the mesh/texture on a { tile_coordinate -> vector_data } map.
static void GPU_DataFromMapboxVectorTile(VectorTileGPU_Data *gpu_data,
                                         VT_Coordinate tile_coordinate, MVT_ProtobufData data,
                                         VT_StyleMap *style_map, VT_SpriteInfo sprite_info) {

    // check if we already have parsed this tile, this should not happen
    {
        const S64 tile_data_index = hmgeti(vector_data_map, tile_coordinate);
        assert(tile_data_index == -1);
    }

    Temp_Arena_Memory scratch = GetScratch();
    const S32 layer_count = LayerCount(data);
    VT_TileGeometry *tile_geometry =
        CreateNewTile(scratch.arena, safe_cast_s32_from_u64(data.size));
    DEBUG_MSG("layer count: %d\n", layer_count);

    U64 ip = 0;
    S32 parsed_layers = 0;
    while (ip < data.size) {
        U64 saved_ip = ip;
        const ProtobufTag layer_tag = TagFromProtobufData(data, &ip);
        assert(layer_tag.field_number == 3);
        assert(layer_tag.wire_type == LEN);
        const U32 layer_size = U32FromVarInt128(data, &ip);
        const U64 layer_end = ip + layer_size;
        String8Array layer_keys = String8ArrayNew(scratch.arena, LAYER_KEYS_MAX);
        ProtobufValueArray layer_values = ProtobufValueArrayNew(scratch.arena, LAYER_VALUES_MAX);

        U32 layer_extent = 4096; // default extent from spec
        MVT_ProtobufDataArray layer_features =
            MVT_ProtobufDataArrayNew(scratch.arena, LAYER_FEATURES_MAX);
        String8 layer_name = {0};

        // parse one layer
        while (ip < layer_end) {
            saved_ip = ip;
            const ProtobufTag layer_field = TagFromProtobufData(data, &ip);
            switch (layer_field.field_number) {
            case LAYER_FIELD_NAME: {
                assert(layer_field.wire_type == LEN);
                layer_name = String8FromProtobufData(data, &ip);
                assert(saved_ip < ip); // ensure we are making progress
            } break;
            case LAYER_FIELD_FEATURES: {
                assert(layer_field.wire_type == LEN);
                const U32 feature_size = U32FromVarInt128(data, &ip);
                MVT_ProtobufDataArrayPush(&layer_features,
                                          (MVT_ProtobufData){data.v + ip, feature_size});
                ip += feature_size;
                assert(ip < data.size);
                assert(saved_ip < ip); // ensure we are making progress
            } break;
            case LAYER_FIELD_KEYS: {
                assert(layer_field.wire_type == LEN);
                // store the keys in a []String8 and the values in a []discriminated union. Although
                // splitting the values depending on type would be easier for the CPU, indexing
                // becomes really cumbersome.
                // These arrays are stored once per layer and passed to the feature parser to use.
                // This also means parsing features has to be deferred after all key-values are
                // decoded. (E.g. not in this loop).
                const String8 key_name = String8FromProtobufData(data, &ip);
                String8ArrayPush(&layer_keys, key_name);
                assert(saved_ip < ip); // ensure we are making progress
            } break;
            case LAYER_FIELD_VALUES: {
                assert(layer_field.wire_type == LEN);
                const U32 value_size = U32FromVarInt128(data, &ip);
                assert(value_size > 0);
                const ProtobufValue value = ProtobufParseValue(data, &ip);
                ProtobufValueArrayPush(&layer_values, value);
                assert(saved_ip < ip); // ensure we are making progress
            } break;
            case LAYER_FIELD_EXTENT: {
                assert(layer_field.wire_type == VARINT);
                layer_extent = U32FromVarInt128(data, &ip);
                assert(saved_ip < ip); // ensure we are making progress
            } break;
            case LAYER_FIELD_VERSION: {
                assert(layer_field.wire_type == VARINT);
                const U32 version = U32FromVarInt128(data, &ip);
                assert(version == 2);
                assert(saved_ip < ip); // ensure we are making progress
            } break;
            default:
                ERROR_MSG("invalid field number: %d\n", layer_field.field_number);
            }
            assert(saved_ip < ip); // ensure we are making progress
        }
        // done parsing 1 layer
        assert(saved_ip < ip); // ensure we are making progress

        // compute the data we need on the GPU
        assert(layer_name.buf); // layer name is required
        // scale every layer to a uniform MVT_MESH_SIZE.
        const F64 scale_factor = (F64)MVT_MESH_SIZE / (F64)layer_extent;
        FeaturesFromProtobuf(tile_geometry, MVT_ProtobufDataSliceFromArray(&layer_features),
                             layer_name, String8SliceFromArray(&layer_keys),
                             ProtobufValueSliceFromArray(&layer_values), tile_coordinate, style_map,
                             scale_factor);
        parsed_layers += 1;
        if (parsed_layers == layer_count) {
            assert(ip == data.size);
        }
    }

// stores the data on the vector_data_arena for persistant storage.
#define VectorDataFieldFromGeometry(Type, dst_slice, src_array)                                    \
    dst_slice = (Type##Slice){.v = arena_alloc_array(&vector_data_arena, Type, (src_array).count), \
                              .count = (src_array).count};                                         \
    memcpy((dst_slice).v, (src_array).d, (size_t)(src_array).count * sizeof(Type));

    // tile vector data, seperated in mesh (polygons) and texture, sprites/lines/circle
    // Transform the tile geometry into vector data that we can store on the GPU and cache for
    // reuse.
    VT_VectorData vector_data = {0};
    VectorDataFieldFromGeometry(Coord2, vector_data.texture_coords, tile_geometry->texture_coords);
    VectorDataFieldFromGeometry(Slice, vector_data.line_strings, tile_geometry->line_strings);
    VectorDataFieldFromGeometry(Slice, vector_data.multi_line_strings,
                                tile_geometry->multi_line_strings);
    VectorDataFieldFromGeometry(S64, vector_data.multi_line_style_indices,
                                tile_geometry->multi_line_style_indices);

    VectorDataFieldFromGeometry(Slice, vector_data.multi_points, tile_geometry->multi_points);
    VectorDataFieldFromGeometry(S64, vector_data.mutli_point_style_indices,
                                tile_geometry->mutli_point_style_indices);

    // render to texture
    {
        clock_t tile_parse_start, tile_parse_end;
        double tile_parse_cpu_time_seconds;

        tile_parse_start = clock();
        // work done here
        // ------------------------------------------------------------------
        TileTextureFromVectorData(&vector_data, style_map, sprite_info, &gpu_data->texture);
        // ------------------------------------------------------------------
        tile_parse_end = clock();
        tile_parse_cpu_time_seconds =
            ((double)(tile_parse_end - tile_parse_start)) / CLOCKS_PER_SEC;
        fprintf(stdout, "TEXTURING: c: %d, r: %d, l: %d: %d verts in %f MS\n", tile_coordinate.col,
                tile_coordinate.row, tile_coordinate.level, tile_geometry->texture_coords.count,
                Thousand(tile_parse_cpu_time_seconds));
    }

    // generate mesh
    {
        clock_t tile_parse_start, tile_parse_end;
        double tile_parse_cpu_time_seconds;

        tile_parse_start = clock();
        // work done here
        // ------------------------------------------------------------------
        gpu_data->mesh = MeshFromPolygonGeometry(&vector_data, tile_geometry, style_map);
        // ------------------------------------------------------------------
        tile_parse_end = clock();
        tile_parse_cpu_time_seconds =
            ((double)(tile_parse_end - tile_parse_start)) / CLOCKS_PER_SEC;
        fprintf(stdout, "TRIANGULATING: c: %d, r: %d, l: %d: %d polys, %d verts in %f MS\n",
                tile_coordinate.col, tile_coordinate.row, tile_coordinate.level,
                tile_geometry->polygon_features.count, tile_geometry->mesh_coords.count,
                Thousand(tile_parse_cpu_time_seconds));
    }

    // cache vector data for faster redraw
    DEBUG_MSG("[INFO] caching vector data for tile: r: %d, c: %d, l: %d\n", tile_coordinate.row,
              tile_coordinate.col, tile_coordinate.level);
    hmput(vector_data_map, tile_coordinate, vector_data);

    temp_arena_memory_end(scratch);
}

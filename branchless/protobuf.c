#include <assert.h>
#include <emmintrin.h>
#include <err.h>
#include <errno.h>
#include <fcntl.h>
#include <immintrin.h>
#include <stdalign.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#if defined(_MSC_VER)
#define INTERNAL_FORCEINLINE __forceinline inline
#elif defined(__clang__) || defined(__GNUC__)
#define INTERNAL_FORCEINLINE __attribute__((always_inline)) inline
#else
#error need force inline for this compiler
#endif

INTERNAL_FORCEINLINE static unsigned long nthset(unsigned long x, unsigned n) {
    return _tzcnt_u64(_pdep_u64(1ULL << n, x)) + 1UL;
}

INTERNAL_FORCEINLINE static __m512i parse_protobuf(const unsigned char *data, unsigned int *consumed_bytes) {
    const __m512i protobuf_bytes = _mm512_loadu_si512(data);
    const __m512i protobuf_data_bytes =
        _mm512_and_si512(protobuf_bytes, _mm512_set1_epi8(0b01111111));

    const __m512i cont_bit_predicate = _mm512_set1_epi8(0b10000000);

    const __m512i high_bit_per_byte = _mm512_and_si512(protobuf_bytes, cont_bit_predicate);
    const __mmask64 ends = _mm512_cmpneq_epi8_mask(cont_bit_predicate, high_bit_per_byte);

    *consumed_bytes = nthset(ends, 15UL);

    const __mmask64 starts = _kor_mask64(_kshiftli_mask64(ends, 1), 1UL);

    // clang-format off
  const __m512i indices_from_set_bits = _mm512_set_epi8(
      0x3F, 0x3E, 0x3D, 0x3C, 0x3B, 0x3A, 0x39, 0x38, 0x37, 0x36, 0x35, 0x34, 0x33, 0x32, 0x31, 0x30,
      0x2F, 0x2E, 0x2D, 0x2C, 0x2B, 0x2A, 0x29, 0x28, 0x27, 0x26, 0x25, 0x24, 0x23, 0x22, 0x21, 0x20,
      0x1F, 0x1E, 0x1D, 0x1C, 0x1B, 0x1A, 0x19, 0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11, 0x10,
      0x0F, 0x0E, 0x0D, 0x0C, 0x0B, 0x0A, 0x09, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x00);

  const __m512i lower_16_starts_to_full = _mm512_set_epi8(
      0x0F, 0x0F, 0x0F, 0x0F,
      0x0E, 0x0E, 0x0E, 0x0E,
      0x0D, 0x0D, 0x0D, 0x0D,
      0x0C, 0x0C, 0x0C, 0x0C,
      0x0B, 0x0B, 0x0B, 0x0B,
      0x0A, 0x0A, 0x0A, 0x0A,
      0x09, 0x09, 0x09, 0x09,
      0x08, 0x08, 0x08, 0x08,
      0x07, 0x07, 0x07, 0x07,
      0x06, 0x06, 0x06, 0x06,
      0x05, 0x05, 0x05, 0x05,
      0x04, 0x04, 0x04, 0x04,
      0x03, 0x03, 0x03, 0x03,
      0x02, 0x02, 0x02, 0x02,
      0x01, 0x01, 0x01, 0x01,
      0x00, 0x00, 0x00, 0x00);

  // add 3, 2, 1, 0 to each 32-bit lane.
  const __m512i start_index_fixup = _mm512_set1_epi32(0x03020100);

    // clang-format on

    const __m512i set_indices_starts = _mm512_maskz_compress_epi8(starts, indices_from_set_bits);

    __m512i compressed_starts =
        _mm512_permutexvar_epi8(lower_16_starts_to_full, set_indices_starts);
    compressed_starts = _mm512_add_epi8(compressed_starts, start_index_fixup);

    const __m512i set_indices_ends = _mm512_maskz_compress_epi8(ends, indices_from_set_bits);
    const __m512i compressed_ends =
        _mm512_permutexvar_epi8(lower_16_starts_to_full, set_indices_ends);

    const __m512i length_per_lane =
        _mm512_maskz_sub_epi8(0x1111111111111111UL, compressed_ends, compressed_starts);

    const __mmask64 byte_0 = 0x1111111111111111UL;
    const __mmask64 byte_1 = _kand_mask64(
        byte_0 << 1UL, _mm512_cmpge_epi8_mask(length_per_lane, _mm512_set1_epi8(1)) << 1UL);
    const __mmask64 byte_2 = _kand_mask64(
        byte_0 << 2UL, _mm512_cmpge_epi8_mask(length_per_lane, _mm512_set1_epi8(2)) << 2UL);
    const __mmask64 byte_3 = _kand_mask64(
        byte_0 << 3UL, _mm512_cmpge_epi8_mask(length_per_lane, _mm512_set1_epi8(3)) << 3UL);

    const __m512i seperated_bytes_0 =
        _mm512_maskz_permutexvar_epi8(byte_0, compressed_starts, protobuf_data_bytes);
    __m512i seperated_bytes_1 =
        _mm512_maskz_permutexvar_epi8(byte_1, compressed_starts, protobuf_data_bytes);
    __m512i seperated_bytes_2 =
        _mm512_maskz_permutexvar_epi8(byte_2, compressed_starts, protobuf_data_bytes);
    __m512i seperated_bytes_3 =
        _mm512_maskz_permutexvar_epi8(byte_3, compressed_starts, protobuf_data_bytes);

    seperated_bytes_1 = _mm512_ror_epi32(seperated_bytes_1, 1);
    seperated_bytes_2 = _mm512_ror_epi32(seperated_bytes_2, 2);
    seperated_bytes_3 = _mm512_ror_epi32(seperated_bytes_3, 3);

    __m512 out_bytes = _mm512_or_epi32(seperated_bytes_0, seperated_bytes_1);
    out_bytes = _mm512_or_epi32(out_bytes, seperated_bytes_2);
    out_bytes = _mm512_or_epi32(out_bytes, seperated_bytes_3);

    return out_bytes;
}

/*
 * conceptually.
 * 64x8 data (raw bytes)
 *
 * 64x8 cont. bit = data & 0b10000000
 * 64x1 cont bit set? = cont.bit == 0b10000000
 *
 * starts = ~shl(cont bit set, 1) & cont bit set? ?? does this work?
 * ends = ~shr(cont bit set, 1) & cont bit set?
 * DCBA9876543210
 *
 * ecceecccecccec
 * 01100111011101 cont bits
 * 10011000100010 ~cont bits -> end positions
 *
 * ecceecccecccec
 * 01100111011101 cont bits
 * 10011000100010 ~cont bits
 * 00110001000101 ~cont bits << 1 | 1 -> start positions
 *
 * compute permutation vector with compression of lut and start indices
 * 16x8 start_indices = compress(lut, starts)
 * 16x8 end_indices = compress(lut, ends)
 *
 * spread out the start_indides to each 16 32-bit lane and add 0x03020100 to it
 * to get the original correct indices into the data
 *
 *
 * spread out the end_indides to each 16 32-bit lane
 *
 * 16x8 (stride 4) length = sread_end_indices - spread_start_indices
 * note that only the lowest byte per lane contains the (length - 1) information
 * (has to be < 4 anyway).
 *
 *
 *
 *
 * permute the data by the perm_indices but masked
 * 16x32 per_lane_0 = perm(data_bytes, perm_indices) & bits 7:0 set
 * 16x32 per_lane_1 = perm(data_bytes, perm_indices) & bits 15:8 set
 * 16x32 per_lane_2 = perm(data_bytes, perm_indices) & bits 23:16 set
 * 16x32 per_lane_3 = perm(data_bytes, perm_indices) & bits 31:24 set
 *
 * shift the corresponding bytes to fix their correct position
 * or all the lanes together
 *
 * now each 32-bit lane holds a parsed varint!!!!
 *
 */

INTERNAL_FORCEINLINE static unsigned int U32FromVarInt128Branchless(const unsigned char *data,
                                               unsigned long *bytes_read) {
    // ASSERT(data.size >= *ip + 8, "Function requires overallocation to safely
    // read 8 bytes from data[ip].");

    unsigned long bytes;
    memcpy(&bytes, data, sizeof(bytes));

    // isolate the highest bit in every byte
    const unsigned long continuation_bits_mask = 0x8080808080808080UL;

    // lower 8 bits contain the set continuation bits
    const unsigned long set_contiuation_bits = _pext_u64(bytes, continuation_bits_mask);

    // this is the size of our varint
    const unsigned long varint_size = __tzcnt_u64(~set_contiuation_bits) + 1L;

    // set the lowest n bytes to all ones
    const unsigned long lowest_n_bytes_ones = (1UL << (varint_size * 8UL)) - 1UL;
    // const unsigned long lowest_n_bytes_ones = _bzhi_u64(bitmask64, varint_size
    // * 8UL);

    // create the pext mask but only pext the lower "size" bytes.
    const unsigned long relevat_bytes_extraction_mask =
        (~continuation_bits_mask) & lowest_n_bytes_ones;

    const unsigned long decoded_val = _pext_u64(bytes, relevat_bytes_extraction_mask);
    *bytes_read = varint_size;
    return (unsigned int)decoded_val;
}

void usage(const char *name) {
    printf("usage: %s --input file --method (baseline | branchless | simd) --iters n [--verify "
           "decoded_nums]",
           name);
    exit(1);
}

typedef struct {
    unsigned char *input_data;
    size_t input_data_size;
    unsigned int *output;
    long iters;
    bool verify;
} CmdArgs;

int main(int argc, char **argv) {

    CmdArgs args = {0};

    if (!(argc == 7 || argc == 9)) {
        usage(argv[0]);
    }

    if (strcmp(argv[1], "--input") != 0) {
        usage(argv[0]);
    }

    {
        int fd = open(argv[2], O_RDONLY);
        if (fd == -1) {
            err(EXIT_FAILURE, "open");
        }

        struct stat sb;
        if (fstat(fd, &sb) == -1) {
            err(EXIT_FAILURE, "fstat");
        }

        args.input_data = mmap(NULL, sb.st_size, PROT_READ, MAP_PRIVATE | MAP_HUGE_2MB, fd, 0);
        args.input_data_size = sb.st_size;
        if (args.input_data == MAP_FAILED) {
            err(EXIT_FAILURE, "mmap");
        }
    }

    if (strcmp(argv[5], "--iters") != 0) {
        usage(argv[0]);
    }

    errno = 0;
    args.iters = strtol(argv[6], NULL, 10);
    if (errno != 0) {
        err(EXIT_FAILURE, "strtol");
    }

    if (strcmp(argv[3], "--method") != 0) {
        usage(argv[0]);
    }

    if (argc == 9) {
        if (strcmp(argv[7], "--verify") != 0) {
            usage(argv[0]);
        } else {
            args.verify = true;
        }
    }

    args.output = mmap(NULL, args.input_data_size * sizeof(int), PROT_READ | PROT_WRITE,
                       MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGE_2MB, -1, 0);
    if (args.input_data == MAP_FAILED) {
        err(EXIT_FAILURE, "mmap");
    }

    if (strcmp(argv[4], "baseline") == 0) {
        for (long iter = 0; iter < args.iters; iter += 1) {
            size_t file_pos = 0;
            int decoded_count = 0;

            while (file_pos < args.input_data_size) {
                unsigned int result = 0;
                int shift = 0;

                for (unsigned int i = 0; i < 5; i += 1, shift += 7) {
                    result |= (unsigned int)(args.input_data[i + file_pos] & 0x7F) << shift;
                    if ((args.input_data[i + file_pos] & 0x80) != 0x80) {
                        file_pos += i + 1;
                        args.output[decoded_count] = result;
                        decoded_count += 1;
                        break;
                    }
                }
            }
        }
    } else if (strcmp(argv[4], "branchless") == 0) {
        for (long iter = 0; iter < args.iters; iter += 1) {

            unsigned long file_pos = 0;
            unsigned int parsed_ints_count = 0;

            while (file_pos < args.input_data_size) {
                unsigned long bytes_read = 0;

                const unsigned int parsed_val =
                    U32FromVarInt128Branchless(&args.input_data[file_pos], &bytes_read);
                args.output[parsed_ints_count] = parsed_val;

                file_pos += bytes_read;
                parsed_ints_count += 1;
            }
        }
    } else if (strcmp(argv[4], "simd") == 0) {
        for (long iter = 0; iter < args.iters; iter += 1) {

            unsigned int file_pos = 0;
            int parsed_ints_count = 0;

            while (file_pos < args.input_data_size) {
                unsigned int consumed_bytes = 0;
                const __m512i parsed_chunk =
                    parse_protobuf(&args.input_data[file_pos], &consumed_bytes);
                _mm512_store_epi32(&args.output[parsed_ints_count], parsed_chunk);
                parsed_ints_count += 16;
                file_pos += consumed_bytes;
            }
        }
    } else {
        usage(argv[0]);
    }

    if (args.verify) {
        int fd = open(argv[8], O_RDONLY);
        if (fd == -1) {
            err(EXIT_FAILURE, "open");
        }

        struct stat file_stats;
        if (fstat(fd, &file_stats) == -1) {
            err(EXIT_FAILURE, "fstat");
        }

        const unsigned int *verification_data =
            mmap(NULL, file_stats.st_size, PROT_READ, MAP_PRIVATE, fd, 0);

        if (verification_data == MAP_FAILED) {
            err(EXIT_FAILURE, "mmap");
        }

        assert(file_stats.st_size % sizeof(int) == 0);
        for (int i = 0; i < file_stats.st_size / sizeof(int); i += 1) {
            if (verification_data[i] != args.output[i]) {
                printf("Verification failed at index %d. expected: %d, got: %d!\n", i,
                       verification_data[i], args.output[i]);
                exit(EXIT_FAILURE);
            }
        }
        printf("Verification successful!\n");
    }

    return EXIT_SUCCESS;
}

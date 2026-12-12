library(Rcpp)

cppFunction('
#include <vector>
#include <cstdint>
#include <cstring>

Rcpp::RawVector encode_varint(Rcpp::NumericVector nums) {
    int n = nums.size();
    std::vector<unsigned char> out;
    out.reserve(n * 2); // Pre-allocate memory to avoid reallocations

    for (int i = 0; i < n; ++i) {
        uint32_t value = static_cast<uint32_t>(nums[i]);
        do {
            unsigned char byte = value & 0x7f;
            value >>= 7;
            if (value != 0)
                byte |= 0x80;
            out.push_back(byte);
        } while (value != 0);
    }

    Rcpp::RawVector res(out.size());
    if (!out.empty()) {
        std::memcpy(&res[0], &out[0], out.size());
    }
    return res;
}
')

decode_varints <- function(bytes) {
  bytes <- as.integer(bytes)
  if (length(bytes) == 0) return(numeric(0))
  
  values <- vector("numeric", length(bytes))
  val_count <- 0
  
  value <- 0
  shift <- 0
  
  for (i in seq_along(bytes)) {
    b <- bytes[i]
    
    # Protect against excessively long varints (max 10 bytes for 64-bit)
    if (shift >= 70) {
      stop("Varint is too long (exceeds maximum 64-bit length)")
    }
    
    value <- value + bitwAnd(b, 0x7f) * 2^shift
    
    if (bitwAnd(b, 0x80) == 0) {
      val_count <- val_count + 1
      values[val_count] <- value
      value <- 0
      shift <- 0
    } else {
      shift <- shift + 7
    }
  }
  
  if (shift != 0) {
    stop("File ends with an incomplete varint")
  }
  
  values[seq_len(val_count)]
}


nums <- round(rexp(1000000, rate = 0.0005), 0)
hist(nums)

encoded_bytes <- encode_varint(nums)

encoded_filename <- "varints.bin"
verify_filename <- "varints_verify.bin"

writeBin(encoded_bytes, encoded_filename, useBytes = TRUE)
file.size(encoded_filename)

writeBin(as.integer(nums), verify_filename, size = 4, useBytes = TRUE)
file.size(verify_filename)

written_bytes <- readBin(encoded_filename,"raw", file.size(encoded_filename))
read_back_ints <- decode_varints(written_bytes)
all(read_back_ints == nums)




CC=clang
TARGET=protobuf
DATA_FILE=varints.bin
VERIFY_FILE=varints_verify.bin
ITERS=100

default: $(TARGET).c
	$(CC) $(TARGET).c -o $(TARGET) -O3 -mtune=native -march=native -g

unoptimized: $(TARGET).c
	$(CC) $(TARGET).c -o unoptimized_$(TARGET) -march=native -g

baseline:
	./$(TARGET) --input $(DATA_FILE) --method baseline --iters $(ITERS)

branchless:
	./$(TARGET) --input $(DATA_FILE) --method branchless --iters $(ITERS)

simd:
	./$(TARGET) --input $(DATA_FILE) --method simd --iters $(ITERS)


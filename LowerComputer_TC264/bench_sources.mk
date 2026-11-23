# Extra source rules for the existing exported Debug makefiles.
# ADS generates equivalent rules when the project is refreshed and rebuilt.
OBJS += src/User/car_link.o src/User/car_odometry.o src/User/tc264_usb_bench.o

BENCH_CC_FLAGS = -cs --dep-file="$(@:.src=.d)" -D__CPU__=tc26xb -fTASKING_C_C___Compiler-Include_paths__-I_.opt --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0

src/User/car_link.src: ../src/User/car_link.c ../src/User/car_link.h
	cctc $(BENCH_CC_FLAGS) -o "$@" "$<"
src/User/car_odometry.src: ../src/User/car_odometry.c ../src/User/car_odometry.h
	cctc $(BENCH_CC_FLAGS) -o "$@" "$<"
src/User/tc264_usb_bench.src: ../src/User/tc264_usb_bench.c ../src/User/tc264_usb_bench.h ../src/User/car_link.h ../src/User/car_odometry.h ../src/User/car_hardware_config.h
	cctc $(BENCH_CC_FLAGS) -o "$@" "$<"
src/User/car_link.o: src/User/car_link.src
	astc -Og -Os --error-limit=42 -o "$@" "$<"
src/User/car_odometry.o: src/User/car_odometry.src
	astc -Og -Os --error-limit=42 -o "$@" "$<"
src/User/tc264_usb_bench.o: src/User/tc264_usb_bench.src
	astc -Og -Os --error-limit=42 -o "$@" "$<"

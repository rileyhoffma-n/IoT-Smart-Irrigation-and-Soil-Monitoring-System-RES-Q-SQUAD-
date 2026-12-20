CFLAGS = -std=c11 -O2 -Wall -Wextra -Wpedantic -I../controller

sim: sim_main.c ../controller/irrigation.c ../controller/irrigation.h
	gcc $(CFLAGS) -o sim sim_main.c ../controller/irrigation.c -lm

run: sim
	mkdir -p out && ./sim | tee out/run_output.txt

plots: run
	python3 plot.py

clean:
	rm -f sim

CC ?= gcc
CFLAGS = -Wall
LDFLAGS = -lm
OBJ = ptp-pi.o print.o

%.o: %.c
	$(CC) $(CFLAGS) -c -o $@ $<

ptp-pi: $(OBJ)
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

clean:
	rm -f $(OBJ) ptp-pi

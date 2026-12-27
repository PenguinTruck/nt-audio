CC ?= gcc
CFLAGS ?= -O2 -Wall -Wextra -Icommon -Isrc
SRCS := src/nt_audio_host.c src/audio_dsp.c src/backend_jack.c src/backend_pulse.c src/backend_pipewire.c src/backend_alsa.c

all: nt-audio-host

nt-audio-host: $(SRCS) src/audio_backend.h src/audio_dsp.h common/shm_audio.h common/shm_video.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) -ljack -lasound -ldl -lm -pthread

test: nt-audio-host
	python3 tests/test_audio.py

clean:
	rm -f nt-audio-host

.PHONY: all test clean

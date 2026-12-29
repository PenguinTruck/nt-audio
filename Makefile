CC ?= gcc
CFLAGS ?= -O2 -Wall -Wextra -Icommon -Isrc
V1_SRCS := src/nt_audio_host.c src/audio_dsp.c src/backend_jack.c src/backend_pulse.c src/backend_pipewire.c src/backend_alsa.c
HDA_LIB_SRCS := src/nt_hda_codec.c src/nt_hda_core.c src/nt_hda_mpqemu.c
HDA_HDRS := src/nt_hda_defs.h src/nt_hda_codec.h src/nt_hda_core.h src/nt_hda_transport.h

all: nt-audio-host nt-hda-host

nt-audio-host: $(V1_SRCS) src/audio_backend.h src/audio_dsp.h common/shm_audio.h common/shm_video.h
	$(CC) $(CFLAGS) -o $@ $(V1_SRCS) -ljack -lasound -ldl -lm -pthread

nt-hda-host: src/nt_hda_host.c $(HDA_LIB_SRCS) $(HDA_HDRS)
	$(CC) $(CFLAGS) -o $@ src/nt_hda_host.c $(HDA_LIB_SRCS) -ljack -ldl -lm -pthread

test_nt_hda: tests/test_nt_hda.c $(HDA_LIB_SRCS) $(HDA_HDRS)
	$(CC) $(CFLAGS) -o $@ tests/test_nt_hda.c $(HDA_LIB_SRCS) -lm -pthread

test: nt-audio-host nt-hda-host test_nt_hda
	./test_nt_hda
	python3 tests/test_audio.py

clean:
	rm -f nt-audio-host nt-hda-host test_nt_hda

.PHONY: all test clean

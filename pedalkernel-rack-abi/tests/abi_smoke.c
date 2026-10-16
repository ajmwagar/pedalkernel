/* Link-level smoke test for the Rust static library's C ABI. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "pedalkernel_rack_abi.h"

int main(int argc, char **argv) {
    if (argc != 2) return 1;
    FILE *source_file = fopen(argv[1], "rb");
    if (source_file == NULL) return 1;
    if (fseek(source_file, 0, SEEK_END) != 0) return 1;
    long source_len = ftell(source_file);
    if (source_len <= 0 || fseek(source_file, 0, SEEK_SET) != 0) return 1;
    char *source = (char *)malloc((size_t)source_len);
    if (source == NULL) return 1;
    if (fread(source, 1, (size_t)source_len, source_file) != (size_t)source_len) return 1;
    fclose(source_file);
    PkRackCreateResult result =
        pk_rack_create((const uint8_t *)source, (size_t)source_len, 48000.0);
    free(source);
    if (result.status != PK_RACK_OK || result.handle == NULL)
        return 2;
    double energy = 0.0;
    for (int i = 0; i < 8192; ++i) {
        float input = (float)sin(2.0 * 3.141592653589793 * 440.0 * i / 48000.0);
        float output = pk_rack_process(result.handle, input);
        if (!isfinite(output)) return 3;
        if (i >= 4096) energy += (double)output * output;
    }
    pk_rack_destroy(result.handle);
    double rms = sqrt(energy / 4096.0);
    printf("abi=%u rms=%g\n", pk_rack_abi_version(), rms);
    return pk_rack_abi_version() == 1 && rms > 0.01 && rms < 10.0 ? 0 : 4;
}

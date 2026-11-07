#include <stdint.h>
typedef struct {uint32_t SR,DR;} RNG_Type;
extern RNG_Type test_rng;
#define RNG (&test_rng)
#define RNG_SR_CECS 2u
#define RNG_SR_SECS 4u
#define RNG_SR_DRDY 1u
extern struct RNG_Handle {RNG_Type *Instance;} hrng;

/* Inert compatibility stub for the rejected C5 VCO init-cap hook.
 *
 * The experimental modes were disabled after they failed RF validation.
 * build.sh and CMake refuse to enable them; this pass-through wrapper is kept
 * only so an old diagnostic link cannot accidentally alter the stock value.
 */
#include <stdint.h>

extern unsigned __real_phy_get_vco_init_new(unsigned freq);

unsigned __wrap_phy_get_vco_init_new(unsigned freq) {
    return __real_phy_get_vco_init_new(freq);
}

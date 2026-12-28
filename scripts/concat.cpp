#include "gea_runtime.h"

// Keep the small-string buffer visible to optimized GCC bounds analysis.
extern void consume(const std::string&);
void formatSlot(double slot) {
  std::string label;
  gea::concatStringsInto(label, "picker-card picker-slot-", gea::host::detail::NumberText(slot));
  consume(label);
}

// The DWARF the geapp ABI records are read from (dwarf-abi.mjs), in four
// variants of one "Home" (VARIANT): the base, a compatible change, a layout
// break and a signature break. Rebuild the fixtures with ./build.sh.
#include <stdint.h>
#include <stdio.h>

namespace gea {

struct Point {
	int x;
	int y;
#if VARIANT == 2
	int z;  // a member added: every Point is larger
#endif
};

struct Shape {
	virtual ~Shape();
	virtual int area() const;
	Point origin;
	uint8_t flags : 3;
	uint8_t kind : 5;
};

enum class Mode : uint8_t { Idle, Busy };

typedef Point Position;

struct Holder {
	Position where;
	Shape *shape;
	Mode mode;
	int (*callback)(const Point &, int);
	char name[12];
	struct {
		short a;
		short b;
	} pair;
};

#if VARIANT == 3
long make(int x);  // the return type changed: callers read the wrong width
extern long counter;
#else
int make(int x);
extern int counter;
#endif
void draw(Holder &holder, const Shape *shape);

// Spellings of one ABI that the compatible variant switches between: a by-value
// parameter's top-level const (the callee's business), and a member named
// through Mbed TLS's MBEDTLS_PRIVATE (`private_x` unless a unit allows private
// access).
#if VARIANT == 1
void tick(const int step, const char *const label);
struct Cipher {
	int private_alg;
	unsigned char private_iv[16];
};
#else
void tick(int step, const char *label);
struct Cipher {
	int alg;
	unsigned char iv[16];
};
#endif
int cipherAlg(const Cipher &cipher);

#if VARIANT == 1
// Compatible: new functions and types, a changed inline body, comments.
struct Extra {
	double value;
};
void extra(Extra *);
inline int twice(int x) { return x + x + 0; }
#else
inline int twice(int x) { return 2 * x; }
#endif

}  // namespace gea

namespace gea {
Shape::~Shape() {}
int Shape::area() const { return origin.x * origin.y + twice(flags); }
#if VARIANT == 3
long make(int x) { return x; }
long counter = 0;
#else
int make(int x) { return x; }
int counter = 0;
#endif
void draw(Holder &holder, const Shape *shape) { holder.shape = const_cast<Shape *>(shape); }
#if VARIANT == 1
void tick(const int step, const char *const label) { counter += step + label[0]; }
int cipherAlg(const Cipher &cipher) { return cipher.private_alg + cipher.private_iv[0]; }
#else
void tick(int step, const char *label) { counter += step + label[0]; }
int cipherAlg(const Cipher &cipher) { return cipher.alg + cipher.iv[0]; }
#endif
#if VARIANT == 1
void extra(Extra *e) { e->value = 1; }
#endif
}  // namespace gea

// GCC rewrites this printf into fputc and describes the call with a typeless
// __builtin_fputc declaration (linkage name fputc), which is no signature.
namespace gea {
void say(FILE *stream, int c) { fprintf(stream, "%c", c); }
}  // namespace gea

// The DWARF the geapp ABI records are read from (dwarf-abi.mjs), in four
// variants of one "Home" (VARIANT): the base, a compatible change, a layout
// break and a signature break. Rebuild the fixtures with ./build.sh.
#include <stdint.h>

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
void extra(Extra *e) { e->value = 1; }
#endif
}  // namespace gea

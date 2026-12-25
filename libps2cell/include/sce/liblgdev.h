#ifndef SCE_LIBLGDEV_H
#define SCE_LIBLGDEV_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Clean-room Logitech USB Steering Wheel (liblgdev) declarations.
 * Stubbed safely as "no USB wheel connected" so PS2 controller code compiles cleanly. */

#define LG_SUCCESS               0
#define LG_ERROR                -1
#define LGERR_NO_MORE_DEVICES   -2
#define LGERR_DEVICE_LOST       -3
#define LGERR_INVALID_PARAMETER -4

#define LG_FALSE                 0
#define LG_TRUE                  1
#define LG_INVALID_DEVICE       -1

#define LGCLASS_WHEEL_A          1
#define LGCLASS_WHEEL_B          2

#define LGHINT_NOENUMNEEDED      0
#define LGHINT_ENUMNEEDED        1
#define LGHINT_IKNOWNUTTIN       2

#define LGASYNC_MODE_WAIT        0
#define LGREADMODE_IMMEDIATE     0
#define LGPROP_CENTERINGENABLED  1

#define LGTYPE_CONSTANT          1
#define LGTYPE_SPRING            2
#define LGTYPE_DAMPER            3
#define LGTYPE_SQUARE            4
#define LGTYPE_TRIANGLE          5

#define LGBUTTON_BUTTON0         (1u << 0)
#define LGBUTTON_BUTTON1         (1u << 1)
#define LGBUTTON_BUTTON2         (1u << 2)
#define LGBUTTON_BUTTON3         (1u << 3)
#define LGBUTTON_BUTTON4         (1u << 4)
#define LGBUTTON_BUTTON5         (1u << 5)
#define LGBUTTON_SQUARE          (1u << 0)
#define LGBUTTON_CROSS           (1u << 1)
#define LGBUTTON_CIRCLE          (1u << 2)
#define LGBUTTON_TRIANGLE        (1u << 3)
#define LGBUTTON_START           (1u << 4)
#define LGBUTTON_SELECT          (1u << 5)
#define LGBUTTON_L1              (1u << 6)
#define LGBUTTON_R1              (1u << 7)
#define LGBUTTON_L2              (1u << 8)
#define LGBUTTON_R2              (1u << 9)

typedef struct lgDevDeviceDesc {
    int           ExistingHandle;
    unsigned char Topology[8];
    unsigned int  DevClass;
    unsigned int  AdditionalControls;
    unsigned int  Flags;
} lgDevDeviceDesc;

typedef struct lgDevPosition {
    unsigned int  Buttons;
    unsigned char Wheel;
    unsigned char Accelerator;
    unsigned char Brake;
    unsigned char CombinedPedals;
    unsigned char POV0;
    unsigned char Reserved[15];
} lgDevPosition;

typedef struct lgDevForceEffect {
    unsigned char Type;
    unsigned char Duration;
    unsigned char StartDelay;
    union {
        struct { unsigned char Magnitude; } constant;
        struct {
            unsigned char Offset;
            unsigned char Deadband;
            unsigned char PositiveSaturation;
            unsigned char NegativeSaturation;
            unsigned char PositiveCoefficient;
            unsigned char NegativeCoefficient;
        } condition;
        struct {
            unsigned char Magnitude;
            unsigned char Offset;
            unsigned char Period;
            unsigned char Phase;
        } periodic;
        unsigned char raw[16];
    } p;
} lgDevForceEffect;

typedef lgDevForceEffect LGForceEffect;

static inline int lgDevInit(void) { return LG_SUCCESS; }
static inline int lgDevEnumHint(int *hint) { if (hint) *hint = LGHINT_NOENUMNEEDED; return LG_SUCCESS; }
static inline int lgDevAEnumHint(int *hint) { if (hint) *hint = LGHINT_NOENUMNEEDED; return LG_SUCCESS; }
static inline int lgDevASync(int mode, int *ret) { (void)mode; if (ret) *ret = LG_SUCCESS; return LG_SUCCESS; }
static inline int lgDevEnumerate(int index, lgDevDeviceDesc *desc) { (void)index; (void)desc; return LGERR_NO_MORE_DEVICES; }
static inline int lgDevOpen(int index, int *handle) { (void)index; if (handle) *handle = LG_INVALID_DEVICE; return LG_ERROR; }
static inline int lgDevClose(int handle) { (void)handle; return LG_SUCCESS; }
static inline int lgDevSetDeviceProperty(int h, int prop, int val) { (void)h;(void)prop;(void)val; return LG_SUCCESS; }
static inline int lgDevRead(int h, int mode, lgDevPosition *pos) { (void)h;(void)mode;(void)pos; return LGERR_DEVICE_LOST; }
static inline int lgDevDownloadForceEffect(int h, int *id, const lgDevForceEffect *e) { (void)h;(void)id;(void)e; return LG_ERROR; }
static inline int lgDevStartForceEffect(int id) { (void)id; return LG_SUCCESS; }
static inline int lgDevAStartForceEffect(int id) { (void)id; return LG_SUCCESS; }
static inline int lgDevStopForceEffect(int id) { (void)id; return LG_SUCCESS; }
static inline int lgDevAUpdateForceEffect(int id, const lgDevForceEffect *e) { (void)id;(void)e; return LG_SUCCESS; }

#ifdef __cplusplus
}
#endif

#endif /* SCE_LIBLGDEV_H */

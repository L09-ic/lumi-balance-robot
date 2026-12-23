typedef struct {uint16_t ch[16]; uint8_t flags; uint32_t tick;} sbus_frame_t;
static sbus_frame_t remote;
#define SBUS_GetLatest(out) ((*(out)=remote),1)
#define SBUS_Poll() ((void)0)

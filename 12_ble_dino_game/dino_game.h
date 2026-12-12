#ifndef DINO_GAME_H_
#define DINO_GAME_H_

#include <stdint.h>

/* Frame period; main.c's WSF timer calls DinoTick() at this rate */
#define DINO_FRAME_MS 33

/* Initialise the display and show the title screen */
void DinoInit(void);

/* Advance the game by one frame (reads SW2, draws, checks collisions) */
void DinoTick(void);

/* Jump (or start / restart) on the next frame, e.g. from a phone command */
void DinoRequestJump(void);

uint32_t DinoGetScore(void);
const char *DinoGetState(void);

/* Implemented in main.c: send a game event to the phone */
void DinoNotify(const char *msg);

#endif /* DINO_GAME_H_ */

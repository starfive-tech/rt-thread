/*
 * Copyright (c) 2022 HPMicro
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef __DRV_TRNG_H__
#define __DRV_TRNG_H__

#define TRNG_CTRL		0x00
#define TRNG_STAT		0x04
#define TRNG_MODE		0x08
#define TRNG_SMODE		0x0C
#define TRNG_IE			0x10
#define TRNG_ISTAT		0x14
#define TRNG_FEATURES		0x1C
#define TRNG_RAND0		0x20
#define TRNG_RAND1		0x24
#define TRNG_RAND2		0x28
#define TRNG_RAND3		0x2C
#define TRNG_RAND4		0x30
#define TRNG_RAND5		0x34
#define TRNG_RAND6		0x38
#define TRNG_RAND7		0x3C
#define TRNG_SEED0		0x40
#define TRNG_SEED1		0x44
#define TRNG_SEED2		0x48
#define TRNG_SEED3		0x4C
#define TRNG_SEED4		0x50
#define TRNG_SEED5		0x54
#define TRNG_SEED6		0x58
#define TRNG_SEED7		0x5C
#define TRNG_AUTOREQ		0x60
#define TRNG_AUTOAGE		0x64
#define TRNG_BUIDCFG		0x68

#define RAND_RESEEDING      BIT(31)
#define RAND_SEEDED         BIT(9)
#define RAND_GENERATING     BIT(30)

//#define TRNG_128BIT         ~BIT(3)
#define TRNG_256BIT		BIT(3)
#define TRNG_MISSION_MODE	BIT(8)
#define TRNG_NONCE_MODE		BIT(2)
#define TRNG_SEED_DONE		BIT(1)
#define TRNG_RAND_DONE		BIT(0)
#define TRNG_GLBL_IE		BIT(31)
#define TRNG_IE_ALL		(BIT(4) | BIT(3) | BIT(2) | BIT(1) | BIT(0))

#define AUTOREQ_DISABLED        (0x0)
#define AUTOAGE_DISABLED        (0x0)

#define TRNG_EXEC_NOP           (0x0)
#define TRNG_GENE_RANDOM        (0x1)
#define TRNG_EXEC_RANDRESEED    (0x2)
#define TRNG_EXEC_NONCRESEED    (0x3)

enum sec_trng_mode {
	PRNG_64BIT = 0,	//TRNG set up for 64bit maximum
	PRNG_128BIT,	//TRNG set up for 128bit maximum
	PRNG_256BIT,	//TRNG set up for 256bit maximum
};

enum sec_opmode {
	POLL_MODE = 0,
	INT_MODE,
};

enum sec_trng_reseed {
	RANDOM_RESEED,
	NONCE_RESEED,
};

struct starfive_trng {
	void *regs;
	uint32_t clk;
	int irq;
	uint32_t mode;
	uint32_t opmode;
	uint32_t reseed;
	uint32_t mission;
};

int rt_hw_trng_init(void);

#endif /* __DRV_TRNG_H__ */

/*
 * Vector form of cfo_ddc_words_c (main/cfo_core.c) with the ESP32-S3's PIE instructions; bit exact with it.
 *
 * void cfo_ddc_pie(const uint32_t *w, size_t pairs, int16_t *ch37, int16_t *ch38, size_t step);
 *   20 * pairs raw words (pairs >= 1) into 2 * pairs complex samples per channel, step int16 from one
 *   sample to the next. w may start at any word: the 16-byte lines around it are loaded, so up to 3 words
 *   before it and 4 words after the last are read.
 *
 * Four words make one vector of 8 int16: Q of each, then I of each, both plus 512. The bias drops out of
 * every output, because the coefficients of the 10 samples add up to zero. One output is a dot product of
 * three such vectors (the third shared with the next output) with Q14 coefficients, rounded once.
 *
 * q0..q2 samples, q3 and q5 coefficients, q4 the line not yet used up, q6 mask, q7 bias.
 */

/* The next four words into \p. Leaves q5 free: q4 keeps its copy. */
	.macro	unpack p
	ee.ld.128.usar.ip	q5, a2, 16
	ee.src.q.qup	\p, q4, q5
	ee.vsr.32	q5, \p			/* by SAR = 10: I down to bits 9:0 */
	ee.vunzip.16	\p, q5			/* the low halves of both: Q ..., I ... */
	ee.andq	\p, \p, q6
	ee.xorq	\p, \p, q7
	.endm

/* Two sums over the vectors \p0, \p1, \p2 into I and Q at \dst. q3 holds the first
 * coefficients; unless \last, it holds the next pair's first afterwards. */
	.macro	two_sums p0, p1, p2, dst, last
	wur.accx_0	a8
	wur.accx_1	a9
	ee.vmulas.s16.accx.ld.ip	q5, a3, 16, \p0, q3
	ee.vmulas.s16.accx.ld.ip	q3, a3, 16, \p1, q5
	ee.vmulas.s16.accx.ld.ip	q5, a3, 16, \p2, q3
	ee.srs.accx	a10, a7, 0
	s16i	a10, \dst, 0
	wur.accx_0	a8
	wur.accx_1	a9
	ee.vmulas.s16.accx.ld.ip	q3, a3, 16, \p0, q5
	ee.vmulas.s16.accx.ld.ip	q5, a3, 16, \p1, q3
	.if	\last
	ee.vmulas.s16.accx	\p2, q5
	.else
	ee.vmulas.s16.accx.ld.ip	q3, a3, 16, \p2, q5
	.endif
	ee.srs.accx	a10, a7, 0
	s16i	a10, \dst, 2
	.endm

	.section .rodata.cfo_ddc_pie, "a"
	.align	16
.Lcoef:
	/* output 0, ch37 I */
	.short 0, -15582, 9630, 9630, 16384, -5063, -13255, 13255
	.short -15582, 0, 15582, -9630, 5063, -16384, 5063, 13255
	.short -9630, 15582, 0, 0, -13255, -5063, 0, 0
	/* output 0, ch37 Q */
	.short 16384, -5063, -13255, 13255, 0, 15582, -9630, -9630
	.short 5063, -16384, 5063, 13255, 15582, 0, -15582, 9630
	.short -13255, -5063, 0, 0, 9630, -15582, 0, 0
	/* output 0, ch38 I */
	.short 0, 15582, -9630, -9630, 16384, -5063, -13255, 13255
	.short 15582, 0, -15582, 9630, 5063, -16384, 5063, 13255
	.short 9630, -15582, 0, 0, -13255, -5063, 0, 0
	/* output 0, ch38 Q */
	.short 16384, -5063, -13255, 13255, 0, -15582, 9630, 9630
	.short 5063, -16384, 5063, 13255, -15582, 0, 15582, -9630
	.short -13255, -5063, 0, 0, -9630, 15582, 0, 0
	/* output 1, ch37 I */
	.short 0, 0, 0, -15582, 0, 0, 16384, -5063
	.short 9630, 9630, -15582, 0, -13255, 13255, 5063, -16384
	.short 15582, -9630, -9630, 15582, 5063, 13255, -13255, -5063
	/* output 1, ch37 Q */
	.short 0, 0, 16384, -5063, 0, 0, 0, 15582
	.short -13255, 13255, 5063, -16384, -9630, -9630, 15582, 0
	.short 5063, 13255, -13255, -5063, -15582, 9630, 9630, -15582
	/* output 1, ch38 I */
	.short 0, 0, 0, 15582, 0, 0, 16384, -5063
	.short -9630, -9630, 15582, 0, -13255, 13255, 5063, -16384
	.short -15582, 9630, 9630, -15582, 5063, 13255, -13255, -5063
	/* output 1, ch38 Q */
	.short 0, 0, 16384, -5063, 0, 0, 0, -15582
	.short -13255, 13255, 5063, -16384, 9630, 9630, -15582, 0
	.short 5063, 13255, -13255, -5063, 15582, -9630, -9630, 15582
.Lconst:
	.short	0x3ff, 0x3ff, 0x3ff, 0x3ff, 0x3ff, 0x3ff, 0x3ff, 0x3ff
	.short	0x200, 0x200, 0x200, 0x200, 0x200, 0x200, 0x200, 0x200

	.section .text.cfo_ddc_pie, "ax"
	.align	4
	.global	cfo_ddc_pie
	.type	cfo_ddc_pie, @function
cfo_ddc_pie:
	entry	a1, 32
	mov	a11, a3				/* pairs left; a3 walks the coefficients */
	add	a12, a6, a6			/* step in bytes */
	movi	a6, .Lconst
	ee.vld.128.ip	q6, a6, 16
	ee.vld.128.ip	q7, a6, 16
	ssai	10
	movi	a7, 14				/* Q14 */
	movi	a8, 8192			/* one half, the start of every sum */
	movi	a9, 0
	movi	a6, .Lcoef
	ee.ld.128.usar.ip	q4, a2, 16
.Lpair:
	mov	a3, a6
	unpack	q0
	unpack	q1
	unpack	q2
	ee.vld.128.ip	q3, a3, 16
	two_sums	q0, q1, q2, a4, 0
	two_sums	q0, q1, q2, a5, 1
	add	a4, a4, a12
	add	a5, a5, a12
	unpack	q0
	unpack	q1
	ee.vld.128.ip	q3, a3, 16
	two_sums	q2, q0, q1, a4, 0
	two_sums	q2, q0, q1, a5, 1
	add	a4, a4, a12
	add	a5, a5, a12
	addi	a11, a11, -1
	bnez	a11, .Lpair
	retw.n
	.size	cfo_ddc_pie, . - cfo_ddc_pie

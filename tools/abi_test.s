	.file	"abi_test.c"
	.text
	.align	1
	.global	k
	.type	k, @function
k:
.LFB2:
	# args = 0, frame = 0, pretend = 0
	# frame_needed = 0, leaf_function = 0
	# uses_anonymous_args = 0
	stm	--sp, r6, r7, lr
.LCFI0:
	mov	r7, r12
	mov	r6, r11
	call	g
	ld.w	r8, r7[0]
	add     r6, r8
	call	g
	ld.w	r12, r7[4]
	add     r12, r6, r12
	ldm	sp++, r6, r7, pc
	.cpool
	.align	2
.L3:
.LFE2:
	.size	k, .-k
	.align	1
	.global	h
	.type	h, @function
h:
.LFB1:
	# args = 8, frame = 0, pretend = 0
	# frame_needed = 0, leaf_function = 0
	# uses_anonymous_args = 0
	stm	--sp, r1, r2, r3, r4, r5, r6, r7, lr
.LCFI1:
	sub     r4, sp, -32
	mov	r7, r12
	mov	r6, r11
	mov	r5, r10
	mov	r3, r9
	mov	r2, r8
	ld.w	r1, r4[0]
	ld.w	r4, r4[4]
	call	g
	add     r7, r6, r7
	add     r5, r7, r5
	add     r3, r5, r3
	add     r2, r3, r2
	add     r1, r2, r1
	add     r12, r1, r4
	ldm	sp++, r1, r2, r3, r4, r5, r6, r7, pc
	.cpool
	.align	2
.L6:
.LFE1:
	.size	h, .-h
	.align	1
	.global	f
	.type	f, @function
f:
.LFB0:
	# args = 0, frame = 0, pretend = 0
	# frame_needed = 0, leaf_function = 0
	# uses_anonymous_args = 0
	pushm	r4-r7, lr
.LCFI2:
	mov	r4, r11
	cp.w	r11, 0
	brgt .L8
	mov	r6, 0
	rjmp    .L9
.L8:
	mov	r5, r12
	mov	r7, 0
	mov	r6, r7
.L10:
	call	g
	ld.w	r8, r5++
	add     r6, r8
	sub     r7, -1
	cp.w	r4, r7
	brgt .L10
.L9:
	mov	r12, r6
	popm	r4-r7, pc
	.cpool
	.align	2
.L13:
.LFE0:
	.size	f, .-f
	.section	.debug_frame,"",@progbits
.Lframe0:
	.int	.LECIE0-.LSCIE0
.LSCIE0:
	.int	0xffffffff
	.byte	0x1
	.string	""
	.uleb128 0x1
	.sleb128 -4
	.byte	0xe
	.byte	0xc
	.uleb128 0xd
	.uleb128 0x0
	.align	2
.LECIE0:
.LSFDE0:
	.int	.LEFDE0-.LASFDE0
.LASFDE0:
	.int	.Lframe0
	.int	.LFB2
	.int	.LFE2-.LFB2
	.byte	0x4
	.int	.LCFI0-.LFB2
	.byte	0xe
	.uleb128 0xc
	.byte	0x11
	.uleb128 0x6
	.sleb128 1
	.byte	0x11
	.uleb128 0x7
	.sleb128 2
	.byte	0x11
	.uleb128 0xe
	.sleb128 3
	.align	2
.LEFDE0:
.LSFDE2:
	.int	.LEFDE2-.LASFDE2
.LASFDE2:
	.int	.Lframe0
	.int	.LFB1
	.int	.LFE1-.LFB1
	.byte	0x4
	.int	.LCFI1-.LFB1
	.byte	0xe
	.uleb128 0x20
	.byte	0x11
	.uleb128 0x1
	.sleb128 1
	.byte	0x11
	.uleb128 0x2
	.sleb128 2
	.byte	0x11
	.uleb128 0x3
	.sleb128 3
	.byte	0x11
	.uleb128 0x4
	.sleb128 4
	.byte	0x11
	.uleb128 0x5
	.sleb128 5
	.byte	0x11
	.uleb128 0x6
	.sleb128 6
	.byte	0x11
	.uleb128 0x7
	.sleb128 7
	.byte	0x11
	.uleb128 0xe
	.sleb128 8
	.align	2
.LEFDE2:
.LSFDE4:
	.int	.LEFDE4-.LASFDE4
.LASFDE4:
	.int	.Lframe0
	.int	.LFB0
	.int	.LFE0-.LFB0
	.byte	0x4
	.int	.LCFI2-.LFB0
	.byte	0xe
	.uleb128 0x14
	.byte	0x11
	.uleb128 0x4
	.sleb128 1
	.byte	0x11
	.uleb128 0x5
	.sleb128 2
	.byte	0x11
	.uleb128 0x6
	.sleb128 3
	.byte	0x11
	.uleb128 0x7
	.sleb128 4
	.byte	0x11
	.uleb128 0xe
	.sleb128 5
	.align	2
.LEFDE4:
	.ident	"GCC: (AVR_32_bit_GNU_Toolchain_3.4.3_820) 4.4.7"

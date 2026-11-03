/* SPDX-License-Identifier: BSD-3-Clause
 * Relocatable, read-only diagnostic. NO stores to Flash/controller registers.
 * No external branches, relocations or runtime calls. r0 points to 8 words.
 * Normal application/interrupts keep running: this is NOT an installer proof.
 */
.syntax unified
.thumb
.section .rodata.remote_ram_probe,"a",%progbits
.balign 4
.global remote_ram_probe_start
.global remote_ram_probe_end
.global remote_ram_probe_code_end
remote_ram_probe_start:
    push {r4-r7,lr}
    mov r7,r0
    mov r0,pc
    str r0,[r7,#0]
    ldr r1,=0x08000000
    ldr r2,=0x00020000
    movs r3,#0
    mvns r3,r3
    ldr r6,=0xedb88320
1:
    ldrb r4,[r1],#1
    eors r3,r3,r4
    movs r5,#8
2:
    lsrs r3,r3,#1
    bcc 3f
    eors r3,r3,r6
3:
    subs r5,r5,#1
    bne 2b
    subs r2,r2,#1
    bne 1b
    mvns r3,r3
    str r3,[r7,#4]
    ldr r1,=0x5c001000 /* DBGMCU_IDCODE */
    ldr r2,[r1]
    str r2,[r7,#8]
    ldr r1,=0x1ff1e880 /* H753 Flash size, KiB */
    ldrh r2,[r1]
    str r2,[r7,#12]
    ldr r1,=0x08020000
    ldr r2,[r1]
    str r2,[r7,#16]
    ldr r2,[r1,#4]
    str r2,[r7,#20]
    ldr r1,=0xe000ed08 /* VTOR, read only */
    ldr r2,[r1]
    str r2,[r7,#24]
    movs r2,#1 /* diagnostic schema */
    str r2,[r7,#28]
    pop {r4-r7,pc}
remote_ram_probe_code_end:
    .balign 4
    .ltorg
remote_ram_probe_end:

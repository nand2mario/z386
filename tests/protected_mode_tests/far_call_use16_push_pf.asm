; A ring-3 ptr16:32 far CALL from above 64 KiB to USE16 faults on its
; second stack push. The #PF frame must save the full caller EIP even
; after the destination descriptor changed the cached CS.D bit.
; Then repair the page and finish a Windows-style INT 30h callback.
bits 32
org 0
base equ 0x10000
stack0 equ 0x38000
stack3 equ 0x31008
stack_low equ 0x30000
stack_pte equ 0x1000 + (stack_low >> 12) * 4
kcs equ 0x28
kds equ 0x10
ucs equ 0x137
uds equ 0x13f
cbcs equ 0x3b

gdt:
    dq 0, 0, 0x00cf93000000ffff, 0, 0, 0x00cf9b010000ffff
    dw 0x67, tss
    db 1, 0x89, 0, 0
    dq 0x0000fb010000ffff        ; User callback, USE16
    dw ldt_end-ldt-1, ldt
    db 1, 0x82, 0, 0
gdt_end:
gdtr:
    dw gdt_end-gdt-1
    dd base+gdt
ldt:
    times 0x26 dq 0
    dq 0x00cffb010000ffff, 0x00cff3000000ffff
ldt_end:
tss:
    dd 0, stack0, kds
    times 23 dd 0
idt:
    times 14 dq 0
    dw pf_handler,kcs
    db 0,0x8e
    dw 0
    times (0x30-15) dq 0
    dw handler,kcs
    db 0,0xee
    dw 0
idt_end:
idtr:
    dw idt_end-idt-1
    dd base+idt
far_ptr:
    dd callback
    dw cbcs
pf_count:
    dd 0

bits 16
callback:
    int 0x30
    ud2
bits 32
handler:
    mov esi,[esp+12]
    mov ebx,1
    cmp dword [esi],far_return
    jne failed
    inc ebx
    cmp word [esi+4],ucs
    jne failed
    inc ebx
    cmp dword [esi+8],near_return
    jne failed
    mov eax,[esi+8]
    mov edx,[esi+4]
    mov ebp,esp
    sub ebp,0x24
    mov [ebp+0x24],eax
    mov word [ebp+0x28],dx
    add esi,12
    mov [esp+12],esi
    iretd

pf_handler:
    pushad
    mov ebx,[esp+36]             ; Report the actual saved EIP on failure
    cmp ebx,far_call
    jne failed
    mov ebx,5
    cmp dword [esp+32],6         ; Not-present user write
    jne failed
    inc ebx
    cmp dword [esp+48],stack3-4
    jne failed
    inc ebx
    mov eax,cr2
    cmp eax,stack_low+0xffc
    jne failed
    inc dword [base+pf_count]
    mov dword [stack_pte],stack_low | 7
    mov eax,cr3
    mov cr3,eax
    popad
    add esp,4
    iretd

failed:
    mov eax,ebx
    out 0xe4,eax
    mov al,0xff
    out 0xe0,al
    jmp $

times 0x800-($-$$) db 0x90
start:
    cli
    lgdt [cs:gdtr]
    lidt [cs:idtr]
    mov ax,kds
    mov ss,ax
    mov ds,ax
    mov esp,stack0
    mov ax,0x30
    ltr ax
    mov ax,0x40
    lldt ax
    mov dword [stack_pte],stack_low | 6
    mov eax,cr3
    mov cr3,eax
    push dword uds
    push dword stack3
    push dword 0x3002
    push dword ucs
    push dword user_start
    iretd

times 0x12000-($-$$) db 0x90
user_start:
    mov ax,uds
    mov ds,ax
    push dword 0x1001a
    call vxdcall
near_return:
    mov ebx,4
    cmp esp,stack3
    jne failed
    mov ebx,8
    cmp dword [cs:pf_count],1
    jne failed
    mov al,1
    out 0xe0,al
    jmp $
vxdcall:
    mov eax,[esp+4]
    ; Replace the service argument with the caller EIP using ordinary stores.
    pop edx
    mov [esp],edx
far_call:
    call far [cs:far_ptr]
far_return:
    ud2

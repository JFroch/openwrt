/* zImage + appended DTB as one loadable ELF segment at 0 (RouterBOOT) */
OUTPUT_ARCH(arm)
PHDRS
{
	load PT_LOAD FLAGS(7);	/* RWX, as arch/arm/boot/compressed/vmlinux */
}
SECTIONS
{
	. = 0;
	.text : { *(.data) } :load
}

SECTIONS
{
  .dma_buffer (NOLOAD) :
  {
    . = ALIGN(32);
    __dma_buffer_start__ = .;
    KEEP(*(.dma_buffer*))
    . = ALIGN(32);
    __dma_buffer_end__ = .;
  } > RAM_D2
}

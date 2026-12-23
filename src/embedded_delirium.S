.section .rodata
.balign 16
.global newdoll_delirium_blob_start
.type newdoll_delirium_blob_start, %object
newdoll_delirium_blob_start:
.incbin "third_party/libdelirium_room.so"
.global newdoll_delirium_blob_end
newdoll_delirium_blob_end:
.size newdoll_delirium_blob_start, newdoll_delirium_blob_end - newdoll_delirium_blob_start
.section .note.GNU-stack,"",%progbits

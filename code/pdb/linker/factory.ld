#include "../../protocol/layout.h"
PHDRS { flash PT_LOAD FLAGS(5); }
SECTIONS {
    .factory PDB_FLASH : { *(.data) } :flash
    ASSERT(SIZEOF(.factory) == PDB_INFO + PDB_PAGE - PDB_FLASH, "factory size")
}

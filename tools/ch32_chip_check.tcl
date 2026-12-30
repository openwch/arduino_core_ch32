# CH32 chip check for WCH-LinkE uploads.
# Before programming, reads the chip ID register of the connected chip and
# stops the upload if it is not a chip of the series selected in Tools > Board.
# A chip ID that can't be read (0xffffffff, read error) only gives a warning,
# so the upload behaves as it did before this check.
#
# Chip ID addresses and values from the WCH SDK (DBGMCU_GetCHIPID /
# DBGMCU_GetDEVID) and the reference manuals. Bits 31:20 name the part
# family, e.g. 0x203 = CH32V203, 0x035 = CH32X035.
#
# Created 30 December 2026 by medtty

# series (build.series) -> chip ID address and part families
set ch32_chip_series {
    CH32V00x  {0x1FFFF7C4 {0x003}}
    CH32VM00X {0x1FFFF704 {0x002 0x004 0x005 0x006 0x007}}
    CH32V10x  {0x1FFFF884 {0x250}}
    CH32L10x  {0x1FFFF704 {0x103}}
    CH32V20x  {0x1FFFF704 {0x203 0x208}}
    CH32V30x  {0x1FFFF704 {0x303 0x305 0x307 0x317}}
    CH32X035  {0x1FFFF704 {0x035 0x033}}
    CH32V4x7  {0x1FFFF704 {0x467}}
}

# part family -> chip name, for the error message
proc ch32_chip_name {family} {
    switch -- $family {
        0x002 { return CH32V002 }
        0x003 { return CH32V003 }
        0x004 { return CH32V004 }
        0x005 { return CH32V005 }
        0x006 { return CH32V006 }
        0x007 { return CH32V007/M007 }
        0x033 { return CH32X033 }
        0x035 { return CH32X035 }
        0x103 { return CH32L103 }
        0x203 { return CH32V203 }
        0x208 { return CH32V208 }
        0x250 { return CH32V103 }
        0x303 { return CH32V303 }
        0x305 { return CH32V305 }
        0x307 { return CH32V307 }
        0x317 { return CH32V317 }
        0x467 { return CH32V407/V467 }
    }
    return ""
}

proc ch32_read_chip_id {addr} {
    # read_memory on newer OpenOCD, mem2array on older ones
    if {[llength [info commands read_memory]]} {
        if {[catch {set id [lindex [read_memory $addr 32 1] 0]}]} {
            return ""
        }
    } elseif {[catch {mem2array a 32 $addr 1}]} {
        return ""
    } else {
        set id $a(0)
    }
    return [format 0x%08x $id]
}

# Which series is the connected chip? Reads the chip ID address of each
# series and returns "<chip name> <series>", or "" if none matches.
proc ch32_find_chip {} {
    global ch32_chip_series
    dict for {series info} $ch32_chip_series {
        lassign $info addr families
        set id [ch32_read_chip_id $addr]
        if {$id eq "" || $id eq "0xffffffff"} {
            continue
        }
        set family [format 0x%03x [expr {$id >> 20}]]
        if {[lsearch -exact $families $family] >= 0} {
            return [list [ch32_chip_name $family] $series $id]
        }
    }
    return ""
}

# Usage: ch32_chip_check <build.series>
proc ch32_chip_check {series} {
    global ch32_chip_series
    if {![dict exists $ch32_chip_series $series]} {
        echo "Chip check: no chip ID list for $series, skipped."
        return
    }
    lassign [dict get $ch32_chip_series $series] addr families
    set id [ch32_read_chip_id $addr]
    if {$id eq "" || $id eq "0xffffffff"} {
        echo "Warn : Chip check: could not read the chip ID at $addr, uploading without the check."
        return
    }
    set family [format 0x%03x [expr {$id >> 20}]]
    if {[lsearch -exact $families $family] >= 0} {
        echo "Chip check: chip ID $id is a [ch32_chip_name $family], matches $series."
        return
    }
    set found [ch32_find_chip]
    if {$found ne ""} {
        lassign $found name real realid
        echo "Error: Chip check: the connected chip is a $name (chip ID $realid), but a $series board is selected."
        echo "Error: Select a $real board in Tools > Board, or connect the $series board. Nothing was written."
    } else {
        echo "Error: Chip check: chip ID $id at $addr is not a $series chip."
        echo "Error: Select the board that matches the chip in Tools > Board, or connect the right board. Nothing was written."
    }
    catch {resume}
    shutdown error
}

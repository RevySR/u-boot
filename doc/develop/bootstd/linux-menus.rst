.. SPDX-License-Identifier: GPL-2.0+

PMON and flat GRUB boot methods
===============================

Each method exposes one bootflow per menu file on a block device.
Select a flow with ``bootflow select <index>`` using the index from
``bootflow scan -l``. The OS name in ``bootflow info`` identifies the
selected menu entry. To select another entry, run
``bootmeth set <method> entry <index>`` and scan again. Entry indices
start at zero. Use ``default`` to restore the file's selection.

PMON
----

The ``pmon`` method reads ``/boot/boot.cfg``. Its ``default N`` selects
entry N, counting from zero. Omitting ``default`` selects entry zero.
Each ``title`` starts an entry with ``kernel``, optional ``initrd`` and
``args``. The first nonempty value of each property applies. An optional
``root`` prefixes file paths. A trailing backslash continues a physical
line. Standard Boot handles menu display.

In a device-qualified path such as ``(usb0,0)/boot/kernel``, the first
number identifies the device. The digit after the comma identifies a
zero-based partition. On an ISO filesystem PMON uses the whole device.
The method also recognizes SCSI optical and disk selectors, ``cd`` and
``wd``. An unqualified path uses the device and partition of the menu.

PMON expands ``$name``, ``${name}`` and ``$$`` in the arguments after
checking the kernel and initrd. An undefined variable fails the boot.
In particular, ``$volid`` looks up the environment variable ``volid``.
Before boot, ``bootflow info`` displays the editable PMON template.
Each boot attempt expands the current template using the current
environment. With ``bootflow scan -b``, an unsupported PMON path fails
that entry and the scan continues to subsequent devices.

GRUB
----

The ``grub`` method reads ``/boot/grub/grub.cfg``. It starts with an
empty variable table, so an initial test for an empty ``grub_cpu``
selects the branch intended for non-GRUB parsers. After reading the active
configuration, the method resolves the final value of ``default``. A
numeric prefix selects a zero-based index among active entries. A name
selects the first entry with a matching title or ``--id``. An unset,
unmatched or out-of-range default selects the first active entry.
An explicit ``bootmeth set grub entry N`` overrides the file's choice.

The method supports ``set name=value``, quoted words, variable expansion
and nested string tests of the form
``if [ lhs = rhs ]; then``, with optional ``else`` and a closing ``fi``.
Quote variable expansions that contain whitespace. The reader rejects
unquoted field splitting. The string comparisons support ``=``, ``==``
and ``!=``.

Use one command per line and close each menu entry with a line
containing ``}``. The chosen body supplies an absolute ``linux`` path
with its arguments and an optional single ``initrd`` path. Both are
relative to the root of the menu filesystem. The reader accepts the
``insmod gzio`` declaration. Inactive branches are skipped, including a
``source`` command in a GRUB-only branch. An unsupported command in the
active configuration produces an error.

For GRUB, ``bootflow info`` displays the resolved arguments from the menu.
Both methods honor edits made with ``bootflow cmdline set`` when booting
the selected flow. A new scan rereads the menus from disk.

Limits and handoff
------------------

A configuration can occupy at most 64 KiB and define up to 64 entries.
Paths use up to 255 bytes and the command line up to 2047 bytes. The
GRUB reader allows 32 variables and 12 levels of conditional nesting.
Platforms that select ``HAVE_LINUX_MENU_BOOT`` implement
``board_boot_linux_menu()`` to load the selected files and supply the
Linux boot ABI.

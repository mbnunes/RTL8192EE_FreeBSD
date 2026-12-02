# Standalone FreeBSD 15 / GhostBSD kernel module for Realtek RTL8192EE PCIe
# Builds against stock /usr/src/sys and links dynamically against rtwn.ko.

SYSDIR?=	/usr/src/sys

KMOD=		if_rtwn_rtl8192ee
SRCS=		r92ee_attach.c r92ee_init.c r92ee_calib.c r92ee_tx.c r92ee_rx.c \
		r92ee.h r92ee_reg.h r92ee_desc.h r92ee_var.h \
		device_if.h bus_if.h pci_if.h \
		opt_bus.h opt_rtwn.h opt_wlan.h

# Match stock FreeBSD 15 rtwn.ko build options so struct rtwn_softc layout matches.
CFLAGS+=	-I${.CURDIR}

opt_rtwn.h:
	@echo "#define RTWN_DEBUG 1" > ${.TARGET}

.include <bsd.kmod.mk>

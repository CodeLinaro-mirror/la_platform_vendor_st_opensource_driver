NFC_DLKM_ENABLED := false

########## Check and set local DLKM flag based on system-wide global flags ##########
ifeq ($(TARGET_KERNEL_DLKM_DISABLE), true)
  ifeq ($(TARGET_KERNEL_DLKM_NFC_OVERRIDE), true)
    NFC_DLKM_ENABLED := true
  endif
else
  NFC_DLKM_ENABLED := true
endif

########## Disable NFC kernel module for shikra tiny_32go Target ##########
ifneq ($(filter shikra_tiny_32go,$(TARGET_BOARD_PLATFORM)$(TARGET_BOARD_SUFFIX)),)
  NFC_DLKM_ENABLED := false
endif

########## Build kernel module based on local DLKM flag status ##########
# Build NFC kernel driver
ifeq ($(NFC_DLKM_ENABLED), true)
ifeq ($(call is-board-platform-in-list, sun canoe lahaina parrot chora malabar bengal shikra taro),true)
  BOARD_VENDOR_KERNEL_MODULES += $(KERNEL_MODULES_OUT)/stm_nfc_i2c.ko
endif
endif

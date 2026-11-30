########## Disable NFC kernel module for shikra tiny_32go Target ##########
ifneq ($(filter shikra_tiny_32go,$(TARGET_BOARD_PLATFORM)$(TARGET_BOARD_SUFFIX)),)
  NFC_DLKM_ENABLED := false
endif

ifeq ($(NFC_DLKM_ENABLED), true)
ifeq ($(call is-board-platform-in-list, sun canoe lahaina parrot chora malabar bengal shikra),true)
  PRODUCT_PACKAGES += stm_nfc_i2c.ko
endif
endif

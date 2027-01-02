# SPDX-License-Identifier: GPL-3.0-only
"""Arreglos de CherryUSB. managed_components no esta en Git: CMakeLists.txt pasa esto cada vez, y lo ya arreglado se queda como esta.
parche_usb.py CARPETA_DE_CHERRYUSB"""
import sys
from pathlib import Path
R = Path(sys.argv[1]); MARCA = "/* LINCE */"
P = {
"class/hub/usbh_hub.c": [
    # El puerto se apaga solo por un error electrico (pasa al desenchufar algo): lo de detras sigue "conectado" y no funciona. Se empieza de nuevo por ahi
    ("            ((portstatus & HUB_PORT_STATUS_CONNECTION) && !hub->child[port].connected)) {", "            ((portstatus & HUB_PORT_STATUS_CONNECTION) && (!hub->child[port].connected || !(portstatus & HUB_PORT_STATUS_ENABLE) /* LINCE */))) {"),
    # Un aviso que no se podia borrar (el hub se acaba de ir) dejaba el hilo dando vueltas para siempre
    ('errorcode:%d\\r\\n", port + 1, mask, ret);\n                    continue;', 'errorcode:%d\\r\\n", port + 1, mask, ret);\n                    break; /* LINCE */'),
    # Un error al preguntar al hub, o no haber canal libre, y ya no se le preguntaba mas: lo que se enchufara despues no salia
    ("        usb_osal_timer_start(hub->int_timer);\n    } else {\n    }\n}", "        usb_osal_timer_start(hub->int_timer);\n    } else if (nbytes != -USB_ERR_SHUTDOWN && hub->connected && hub->int_timer) { /* LINCE */\n        usb_osal_timer_start(hub->int_timer);\n    }\n}"),
    ("    usbh_submit_urb(&hub->intin_urb);\n}", "    if (usbh_submit_urb(&hub->intin_urb) < 0 && hub->connected && hub->parent && hub->parent->connected) { /* LINCE */\n        usb_osal_timer_start(hub->int_timer);\n    }\n}"),
    ("    struct usbh_hub *hub = (struct usbh_hub *)arg;\n\n    usbh_int_urb_fill(", "    struct usbh_hub *hub = (struct usbh_hub *)arg;\n\n    if (!hub->connected || hub->intin_urb.hcpriv) return; /* LINCE: ya hay una pregunta en marcha */\n    usbh_int_urb_fill("),
    # De vez en cuando se miran los puertos en los que no hay nada funcionando: si hay algo enchufado, se intenta otra vez. Los que funcionan no se tocan
    ("static void usbh_hub_thread(CONFIG_USB_OSAL_THREAD_SET_ARGV)\n{", """/* LINCE */
volatile uint32_t lince_usb_vuelta, lince_usb_otra, lince_usb_falla;
static bool lince_mira(struct usbh_hub *hub, uint32_t n)
{
    static uint8_t veces[CONFIG_USBHOST_MAX_EXTHUBS + 2][16];
    struct hub_port_status st;
    uint16_t m = 0;
    for (uint8_t p = 0; p < hub->nports && p < 15; p++) {
        uint8_t *v = &veces[hub->index % (CONFIG_USBHOST_MAX_EXTHUBS + 2)][p];
        if (hub->child[p].connected) { *v = 0; if (hub->is_roothub && usbh_hub_get_portstatus(hub, p + 1, &st) >= 0 && (st.wPortStatus & HUB_PORT_STATUS_CONNECTION) && !(st.wPortStatus & HUB_PORT_STATUS_ENABLE)) m |= (uint16_t)(1u << (p + 1)); continue; }
        if (usbh_hub_get_portstatus(hub, p + 1, &st) < 0) { lince_usb_falla = lince_usb_falla + 1; break; }
        if (!(st.wPortStatus & HUB_PORT_STATUS_CONNECTION)) { *v = 0; continue; }
        if (*v < 250) (*v)++;
        if (*v <= 4 || n % 8 == 0) m |= (uint16_t)(1u << (p + 1));
    }
    if (!m) return false;
    lince_usb_otra = lince_usb_otra + 1;
    memcpy(hub->int_buffer, &m, hub->is_roothub ? 1 : 2);
    usbh_hub_events(hub);
    return true;
}
static void lince_repaso(struct usbh_hub *hub, uint32_t n, int prof)
{
    if (!hub->connected || prof > 4 || lince_mira(hub, n)) return;
    for (uint8_t p = 0; p < hub->nports; p++) {
        struct usbh_hubport *h = &hub->child[p];
        if (!h->connected) continue;
        for (uint8_t i = 0; i < h->config.config_desc.bNumInterfaces && i < CONFIG_USBHOST_MAX_INTERFACES; i++) {
            const struct usbh_class_driver *d = h->config.intf[i].class_driver;
            if (d && d->driver_name && !strcmp(d->driver_name, "hub") && h->config.intf[i].priv) { lince_repaso((struct usbh_hub *)h->config.intf[i].priv, n, prof + 1); break; }
        }
    }
}

static void usbh_hub_thread(CONFIG_USB_OSAL_THREAD_SET_ARGV)
{"""),
    ("        ret = usb_osal_mq_recv(bus->hub_mq, (uintptr_t *)&hub, USB_OSAL_WAITING_FOREVER);\n        if (ret < 0) {\n            continue;", "        ret = usb_osal_mq_recv(bus->hub_mq, (uintptr_t *)&hub, 5000); /* LINCE */\n        lince_usb_vuelta = lince_usb_vuelta + 1;\n        if (ret < 0) {\n            static uint32_t lince_n;\n            lince_repaso(&bus->hcd.roothub, ++lince_n, 0);\n            continue;"),
    ("    if (hub) {\n        if (hub->intin) {", "    if (hub) {\n        hub->connected = false; /* LINCE */\n        if (hub->intin) {"),
    ('                USB_LOG_ERR("Failed to debounce port %u\\r\\n", port + 1);\n                break;', '                USB_LOG_ERR("Failed to debounce port %u\\r\\n", port + 1);\n                if (!hub->is_roothub) usb_osal_timer_start(hub->int_timer); /* LINCE */\n                break;'),
],
"port/dwc2/usb_hc_dwc2.c": [
    ("                }\n            }\n        } else {\n        }\n    }\n\n    /* Check for an overcurrent */", "                }\n            }\n        } else if (hprt0 & USB_OTG_HPRT_PCSTS) { /* LINCE: el puerto se ha apagado solo, con todo enchufado. Antes no se hacia nada */\n            lince_usb_apagon++;\n            bus->hcd.roothub.int_buffer[0] = (1 << 1);\n            usbh_hub_thread_wakeup(&bus->hcd.roothub);\n        }\n    }\n\n    /* Check for an overcurrent */"),
    ("static void dwc2_port_irq_handler(struct usbh_bus *bus)\n{", "volatile uint32_t lince_usb_apagon; /* LINCE */\nstatic void dwc2_port_irq_handler(struct usbh_bus *bus)\n{"),
    ("    if (!(USB_OTG_HPRT & USB_OTG_HPRT_PCSTS) || !urb->hport->connected) {", "    if (!(USB_OTG_HPRT & USB_OTG_HPRT_PCSTS) || !(USB_OTG_HPRT & USB_OTG_HPRT_PENA) /* LINCE */ || !urb->hport->connected) {"),
    # Lo que pasaba cuando una pregunta se queda sin respuesta: se ve con la orden usb
    ("int usbh_submit_urb(struct usbh_urb *urb)\n{", "uint32_t lince_usb_to[8]; /* LINCE */\nint usbh_submit_urb(struct usbh_urb *urb)\n{"),
    ("errout_timeout:\n    urb->timeout = 0;", "errout_timeout:\n    lince_usb_to[0]++; lince_usb_to[1] = USB_OTG_HC(chidx)->HCCHAR; lince_usb_to[2] = USB_OTG_HC(chidx)->HCINT; lince_usb_to[3] = USB_OTG_HC(chidx)->HCTSIZ; lince_usb_to[4] = USB_OTG_GLB->HNPTXSTS; lince_usb_to[5] = (uint32_t)chan->ep0_state | (uint32_t)chidx << 8; lince_usb_to[6] = USB_OTG_HC(chidx)->HCINTMSK; lince_usb_to[7] = USB_OTG_HOST->HAINTMSK; /* LINCE */\n    urb->timeout = 0;"),
    # Un canal soltado que el USB aun no ha parado no se vuelve a dar: lo que se pidiera por el no salia nunca
    ("        if (!g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[chidx].inuse) {", "        if (!g_dwc2_hcd[bus->hcd.hcd_id].chan_pool[chidx].inuse && !(USB_OTG_HC(chidx)->HCCHAR & USB_OTG_HCCHAR_CHENA)) { /* LINCE */"),
    ("    urb = chan->urb;\n    //printf(\"s1:%08x\\r\\n\", chan_intstatus);", "    urb = chan->urb;\n    if (!urb) { USB_OTG_HC(ch_num)->HCINT = chan_intstatus; return; } /* LINCE */\n    //printf(\"s1:%08x\\r\\n\", chan_intstatus);"),
    # Dos hilos parando lo mismo a la vez: el segundo se encontraba el canal ya suelto
    ("    chan = (struct dwc2_chan *)urb->hcpriv;\n\n    dwc2_halt(bus, chan->chidx);", "    chan = (struct dwc2_chan *)urb->hcpriv;\n    if (!chan) { /* LINCE */\n        usb_osal_leave_critical_section(flags);\n        return -USB_ERR_INVAL;\n    }\n\n    dwc2_halt(bus, chan->chidx);"),
],
"core/usbh_core.c": [
    # El cerrojo se borraba con otro hilo dentro
    ("        if (hport->mutex) {\n            usb_osal_mutex_delete(hport->mutex);", "        if (hport->mutex) {\n            usb_osal_mutex_t lince_m = hport->mutex; /* LINCE */\n            usb_osal_mutex_take(lince_m);\n            hport->mutex = NULL;\n            usb_osal_mutex_give(lince_m);\n            usb_osal_msleep(30); /* los que esperaban entran, ven que ya no hay aparato y salen */\n            usb_osal_mutex_delete(lince_m);"),
    ("    urb = &hport->ep0_urb;\n\n    usb_osal_mutex_take(hport->mutex);", "    urb = &hport->ep0_urb;\n\n    if (!hport->connected || !hport->mutex) { /* LINCE */\n        return -USB_ERR_NOTCONN;\n    }\n    usb_osal_mutex_t lince_c = hport->mutex;\n    usb_osal_mutex_take(lince_c);"),
    ("        ret = urb->actual_length;\n    }\n\n    usb_osal_mutex_give(hport->mutex);\n    return ret;", "        ret = urb->actual_length;\n    }\n\n    usb_osal_mutex_give(lince_c);\n    return ret;"),
],
}
for f, l in P.items():
    p = R / f; t = p.read_text(encoding="utf-8"); crlf = "\r\n" in t; t = t.replace("\r\n", "\n"); a = t
    for v, n in l:
        if n in t: continue
        if t.count(v) != 1: sys.exit(f"{f}: CherryUSB ha cambiado, mira el parche: {v[:70]!r}")
        t = t.replace(v, n)
    if t != a: p.write_text(t.replace("\n", "\r\n") if crlf else t, encoding="utf-8", newline=""); print("arreglado", f)

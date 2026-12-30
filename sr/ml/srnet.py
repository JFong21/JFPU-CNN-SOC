"""The super-resolution network (float and quantization-aware), shared by training, quantizing and
the reports.

    LR luma (uint8) -> conv3x3 1->C, ReLU -> (L-2) x [conv3x3 C->C, ReLU] -> conv3x3 C->4
                    -> the 4 outputs of each LR pixel are its 2x2 HR pixels' residuals (pixel shuffle)
    HR = bicubic x2 of the LR picture + residual

The bicubic part costs the network nothing in hardware: the display computes bicubic on the fly
anyway (it shows it beside the network's picture), so the engine only makes the residual.
Zero padding at the picture's edges, as the hardware does.
"""
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F


class SRNet(nn.Module):
    def __init__(self, c=16, layers=4, skip="bicubic"):
        super().__init__()
        chans = [1] + [c] * (layers - 1) + [4]
        self.convs = nn.ModuleList(nn.Conv2d(chans[i], chans[i + 1], 3, padding=1) for i in range(layers))
        self.skip = skip
        # the last layer starts near zero: the net starts as plain bicubic
        nn.init.normal_(self.convs[-1].weight, std=1e-3)
        nn.init.zeros_(self.convs[-1].bias)

    def residual(self, x):
        """x: (N,1,h,w) LR luma in pixel units (0..255) -> (N,1,2h,2w) residual in pixel units"""
        h = x / 64.0
        for i, cv in enumerate(self.convs):
            h = cv(h)
            if i < len(self.convs) - 1:
                h = F.relu(h)
        return F.pixel_shuffle(h * 16.0, 2)

    def forward(self, x, bic):
        r = self.residual(x)
        if self.skip == "nearest":
            return F.interpolate(x, scale_factor=2, mode="nearest") + r
        return bic + r


def macs_per_lr_pixel(c, layers):
    chans = [1] + [c] * (layers - 1) + [4]
    return sum(9 * chans[i] * chans[i + 1] for i in range(layers))


def run_float(net, lr):
    """the float network on one uint8 LR picture -> float HR (without the final rounding)"""
    from srdata import imresize
    bic = imresize(lr.astype(np.float64), 2.0)
    with torch.no_grad():
        x = torch.from_numpy(lr.astype(np.float32))[None, None]
        b = torch.from_numpy(bic.astype(np.float32))[None, None]
        return net(x, b)[0, 0].numpy().astype(np.float64)

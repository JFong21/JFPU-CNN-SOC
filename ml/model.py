import torch.nn as nn


def make_model():
    return nn.Sequential(
        nn.Conv2d(1, 8, 3), nn.ReLU(), nn.MaxPool2d(2),
        nn.Conv2d(8, 16, 3), nn.ReLU(), nn.MaxPool2d(2),
        nn.Flatten(), nn.Linear(400, 10))


def to_input(pixels_u8):
    """Float input the model trains on: the same int8 the hardware sees, times 1/128.

    The ROM holds pixel >> 1 (0..127). Training on exactly that keeps the input
    quantization lossless: s_in = 1/128 and x_int = pixel >> 1.
    """
    return (pixels_u8 >> 1).float() / 128.0

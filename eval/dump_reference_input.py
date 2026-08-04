import numpy as np
from PIL import Image
p = 'src/gap/examples/pulp-frontnet/app/networks/frontnet-160x32-bgaug/hex/inputs.hex'
img = np.fromfile(p, dtype=np.uint8).reshape(96, 160)
Image.fromarray(img).save('ref.png')
print(img.shape, img.min(), img.max())
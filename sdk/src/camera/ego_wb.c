/* Shift NV12 chroma so the right sensor follows the left sensor. */
void ego_uv_mean(const unsigned char *y, int w, int h, int step, int *ou, int *ov)
{
	const unsigned char *uv;
	long su = 0;
	long sv = 0;
	long bu = 0;
	long bv = 0;
	int c = 0;
	int bc = 0;
	int yy, xx;

	if (w < 2 || h < 2)
		return;
	if (step < 4)
		step = 4;
	uv = y + w * h;
	for (yy = 0; yy < h; yy += step) {
		int row = (yy / 2) * w;
		for (xx = 0; xx < w; xx += step) {
			int yv = y[yy * w + xx];
			int u = uv[row + (xx & ~1)];
			int v = uv[row + (xx & ~1) + 1];
			su += u;
			sv += v;
			c++;
			if (yv >= 150) {
				bu += u;
				bv += v;
				bc++;
			}
		}
	}
	if (bc >= 32) {
		*ou = (int)(bu / bc);
		*ov = (int)(bv / bc);
		return;
	}
	if (c < 1)
		c = 1;
	*ou = (int)(su / c);
	*ov = (int)(sv / c);
}

void ego_uv_add(unsigned char *p, int n, int du, int dv)
{
	unsigned char tu[256];
	unsigned char tv[256];
	int i;

	for (i = 0; i < 256; i++) {
		int u = i + du;
		int v = i + dv;
		if (u < 0)
			u = 0;
		else if (u > 255)
			u = 255;
		if (v < 0)
			v = 0;
		else if (v > 255)
			v = 255;
		tu[i] = (unsigned char)u;
		tv[i] = (unsigned char)v;
	}
	for (i = 0; i + 7 < n; i += 8) {
		p[i] = tu[p[i]];
		p[i + 1] = tv[p[i + 1]];
		p[i + 2] = tu[p[i + 2]];
		p[i + 3] = tv[p[i + 3]];
		p[i + 4] = tu[p[i + 4]];
		p[i + 5] = tv[p[i + 5]];
		p[i + 6] = tu[p[i + 6]];
		p[i + 7] = tv[p[i + 7]];
	}
	for (; i + 1 < n; i += 2) {
		p[i] = tu[p[i]];
		p[i + 1] = tv[p[i + 1]];
	}
}

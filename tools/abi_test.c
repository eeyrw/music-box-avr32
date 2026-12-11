extern void g(void);

int f(int *p, int n)
{
	int s = 0;
	for (int i = 0; i < n; i++) {
		g();
		s += p[i];
	}
	return s;
}

int h(int a, int b, int c, int d, int e, int ff, int gg)
{
	g();
	return a + b + c + d + e + ff + gg;
}

int k(int *p, int n)
{
	int s = 0;
	g();
	s = p[0] + n;
	g();
	return s + p[1];
}

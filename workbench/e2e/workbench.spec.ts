import { expect, test } from '@playwright/test';

test('launch a real episode, observe live motion, and reopen its recording', async ({page}) => {
  await page.goto('/');
  await page.getByRole('combobox', {name:'Scenario', exact:true}).selectOption('empty_perpendicular');
  await page.getByRole('combobox', {name:'ADAS stack', exact:true}).selectOption('hybrid_astar');
  await page.getByRole('combobox', {name:'Live pacing', exact:true}).selectOption('8');
  await expect(page.locator('.canvas canvas')).toBeVisible();
  await page.getByRole('button',{name:'Launch simulation'}).click();
  await expect(page.getByTestId('tick')).toHaveText(/TICK [1-9]\d*\s*\//,{timeout:12_000});
  await expect(page.getByTestId('speed')).toHaveText(/^-?(?!0\.00 m\/s$)\d+\.\d{2} m\/s$/,{timeout:10_000});
  const status = page.locator('.status');
  await expect(status).toHaveText(/COMPLETED/, {timeout:45_000});
  const id = (await status.innerText()).split(' · ')[1];
  await page.getByRole('button',{name:'Run Explorer'}).click();
  await page.getByRole('button',{name:new RegExp(`Open run ${id}`)}).click();
  await expect(page.getByTestId('tick')).toHaveText(/TICK 0 \/ [1-9]/);
  await page.getByRole('button',{name:'Next step'}).click();
  await expect(page.getByTestId('tick')).toHaveText(/TICK 1 \//);
  await page.getByRole('button',{name:'Show telemetry charts'}).click();
  await expect(page.getByLabel('Plot against simulation time').locator('canvas').first()).toBeVisible();
});

test('compare Hybrid A* and State Lattice recordings using one timeline', async ({page,request}) => {
  test.setTimeout(120_000);
  const launch = async (stack_id: string) => {
    const response = await request.post('/api/runs',{data:{scenario_id:'empty_perpendicular',slot:0,stack_id,pace:0}});
    expect(response.status()).toBe(202);
    const {id} = await response.json();
    await expect.poll(async () => {
      const state = await request.get(`/api/runs/${id}`);
      return (await state.json()).status;
    }, {timeout:45_000}).toBe('completed');
    return id as string;
  };
  const a = await launch('hybrid_astar');
  const b = await launch('state_lattice');
  await page.goto('/');
  await page.getByRole('button',{name:'Run Explorer'}).click();
  await page.getByRole('combobox',{name:'Run A',exact:true}).selectOption(a);
  await page.getByRole('combobox',{name:'Run B',exact:true}).selectOption(b);
  await page.getByRole('button',{name:'Compare runs'}).click();
  await expect(page.getByRole('heading',{name:'Paired replay'})).toBeVisible();
  for (const label of ['A','B']) {
    const replay = page.getByRole('region',{name:`Run ${label} replay`});
    await expect(replay.locator('.canvas canvas')).toBeVisible();
    await expect(page.getByTestId(`comparison-tick-${label}`)).toHaveText(/TICK 0 \/ [1-9]/);
  }
  const mapA = page.getByRole('region',{name:'Run A replay'});
  const mapB = page.getByRole('region',{name:'Run B replay'});
  const center = async (map: typeof mapA) => {
    const box = await map.locator('.canvas').boundingBox();
    if (!box) throw new Error('Comparison canvas has no viewport');
    return {x:box.x+box.width/2,y:box.y+box.height/2};
  };
  const worldX = async (map: typeof mapA) => {
    const cursor = map.getByText(/^XY /);
    await expect(cursor).toHaveText(/^XY -?\d+\.\d+,/);
    return Number((await cursor.innerText()).slice(3).split(',')[0]);
  };
  const p = await center(mapA);
  await page.mouse.move(p.x,p.y);
  const before = await worldX(mapA);
  await page.mouse.down();
  await page.mouse.move(p.x+60,p.y,{steps:4});
  await page.mouse.up();
  await page.mouse.move(p.x,p.y);
  const after = await worldX(mapA);
  expect(Math.abs(after-before)).toBeGreaterThan(.1);
  const q = await center(mapB);
  await page.mouse.move(q.x,q.y);
  expect(Math.abs(await worldX(mapB)-after)).toBeLessThan(.05);
  const timeline = page.getByRole('slider',{name:'Comparison timeline'});
  await timeline.press('ArrowRight');
  for (const label of ['A','B']) await expect(page.getByTestId(`comparison-tick-${label}`)).toHaveText(/TICK 1 \//);
  await expect(page.getByRole('table',{name:'Comparison metrics'})).toBeVisible();
  await page.getByRole('combobox',{name:'Signal group'}).selectOption('Goal distance');
  await expect(page.getByLabel('Plot against simulation time').locator('canvas').first()).toBeVisible();
  await timeline.press('End');
  await expect(page.getByTestId('comparison-tick-A')).not.toHaveText(/TICK [01] \//);
  await expect(page.getByTestId('comparison-tick-B')).not.toHaveText(/TICK [01] \//);
});